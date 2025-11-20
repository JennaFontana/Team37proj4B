// ****************************************************************
// * TEAM37: Jenna Fontana and Jane Park
// * CPEG222 servo_main, 10/6/25
// * NucleoF466RE CMSIS STM32F4xx example
// ****************************************************************
#include "stm32f4xx.h"
#include "UART2.h"
#include <stdio.h>
#include "potentiometer.h"
#include <stdbool.h>
#include "SSD_Array.h" 


#define FREQUENCY   16000000UL // 16 MHz  
#define SERVO3_PIN    (6) // Assuming servo motor 3 control pin is connected to GPIOC pin 6
#define SERVO3_PORT   (GPIOC)

#define SERVO1_PIN    (9) // Assuming servo motor 1 control pin is connected to GPIOC pin 9
#define SERVO1_PORT   (GPIOC)

#define IR_SENSOR_PORT   (GPIOC)
#define IR_SENSOR1 (1)
#define IR1_PORT (GPIOC)
#define IR_SENSOR2 (2)
#define IR2_PORT (GPIOC)
#define IR_SENSOR3 (3)
#define IR3_PORT (GPIOC)
#define IR_SENSOR4 (4)
#define IR4_PORT (GPIOC)

uint32_t IRSensorReading = 0; // Variable to hold IR sensor readings

volatile bool Firstpassed = false; 
 

uint32_t pulse_width = 0; //removed volatile not used in an interrupt
uint32_t pulse_width2 = 0;
volatile bool FORWARD = true;
volatile bool PAUSE = true;
volatile int digitSelect = 0;
volatile uint16_t displayValue = 0;

void PWM_Output_PC6_PC9_Init(void) {
	// Enable GPIOC and TIM3 clocks
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
	// Set PC6 to alternate function (AF2 for TIM3_CH1)
	GPIOC->MODER &= ~(0x3 << (SERVO3_PIN * 2));
	GPIOC->MODER |=  (0x2 << (SERVO3_PIN * 2)); // Alternate function
	GPIOC->AFR[0] &= ~(0xF << (SERVO3_PIN * 4));
	GPIOC->AFR[0] |=  (0x2 << (SERVO3_PIN * 4)); // AF2 = TIM3

	GPIOC->MODER &= ~(0x3 << (SERVO1_PIN * 2));
	GPIOC->MODER |=  (0x2 << (SERVO1_PIN * 2)); // Alternate function
	GPIOC->AFR[1] &= ~(0xF << (SERVO1_PIN - 8) * 4);
	GPIOC->AFR[1] |=  (0x2 << (SERVO1_PIN - 8) * 4); // AF2 = TIM3

	// Configure TIM3 for PWM output on CH1 (PC6)
	TIM3->PSC = (FREQUENCY/1000000) - 1; // 16 MHz / 16 = 1 MHz timer clock (1us resolution)
	TIM3->ARR = 19999; // Period for 50 Hz

	TIM3->CCR1 = 1500; // Duty cycle (1.475 ms pulse width)
	TIM3->CCMR1 &= ~(TIM_CCMR1_OC1M);
	TIM3->CCMR1 |= (6 << TIM_CCMR1_OC1M_Pos); // PWM mode 1
	TIM3->CCMR1 |= TIM_CCMR1_OC1PE; // Preload enable
	TIM3->CCER |= TIM_CCER_CC1E; // Enable CH1 output (PC6)

	TIM3->CCR4 = 1500;
    TIM3->CCMR2 &= ~(TIM_CCMR2_OC4M);
    TIM3->CCMR2 |= (6 << TIM_CCMR2_OC4M_Pos);
    TIM3->CCMR2 |= TIM_CCMR2_OC4PE;
    TIM3->CCER |= TIM_CCER_CC4E; // Enable CH4 output (PC9)

	TIM3->CR1 |= TIM_CR1_ARPE; // Auto-reload preload enable
	TIM3->EGR = TIM_EGR_UG; // Generate update event
	TIM3->CR1 |= TIM_CR1_CEN; // Enable timer
}


void servo3_angle_set(int angle) {
	pulse_width = 1500 - (500 * (angle/45.0)); // Map angle to pulse width (1ms to 2ms)
	TIM3->CCR1 = pulse_width;
}

void servo1_angle_set(int angle) {
    pulse_width2 = 1500 + (500 * (angle/45.0)); 
    TIM3->CCR4 = pulse_width2; // Use CH4 (PC9)
}

// External interrupt handler for button press
void EXTI15_10_IRQHandler(void) {
  if (EXTI->PR & (1 << 13)) { // Check if the interrupt is from BTN_PIN
	if (PAUSE == false){
		PAUSE = true;
		EXTI->PR |= (1 << 13);    // Clear the pending interrupt
		uart2_send_string("paused");
	}
	else if (PAUSE == true){
		FORWARD = !FORWARD;
		EXTI->PR |= (1 << 13);
		uart2_send_string("reversing");
		PAUSE = false;
	}
  }
}

volatile int current_angle = 0;
volatile uint32_t last_rising = 0;
volatile uint32_t last_falling = 0;
volatile uint32_t hall_pulse_width = 0;
volatile uint8_t waiting_for_falling = 0;
int min_pulse_width = 32; // minimum encoder pulse width in microseconds
int max_pulse_width = 1076; // maximum encoder pulse width in microseconds

// TIM3 input capture interrupt handler for PC7 (CH2)
void TIM3_IRQHandler(void) {
	if (TIM3->SR & TIM_SR_CC2IF) { // Check if CC2IF is set
		TIM3->SR &= ~TIM_SR_CC2IF; // Clear interrupt flag
		if (!waiting_for_falling) {
			last_rising = TIM3->CCR2;
			// Switch to capture falling edge
			TIM3->CCER |= TIM_CCER_CC2P; // Set to falling edge
			waiting_for_falling = 1;
		} else {
			last_falling = TIM3->CCR2;
			if (last_falling >= last_rising){
				if (last_falling - last_rising < 1100){ 
				pulse_width = last_falling - last_rising;
				current_angle = (pulse_width - min_pulse_width)*360/(max_pulse_width - min_pulse_width);
				}
			} else {
			hall_pulse_width = (0xFFFF - last_rising) + last_falling + 1;
			// Switch back to capture rising edge
			TIM3->CCER &= ~TIM_CCER_CC2P; // Set to rising edge
			waiting_for_falling = 0;
			}
		}
	}
}

// Timer that generates a 0.5 ms interrupt to update the SSD array every 2 milliseconds
void TIM2_IRQHandler(void){
  if(TIM2->SR & TIM_SR_UIF){ // Check if the update interrupt flag is set

    digitSelect = (digitSelect + 1) % 4; // Cycle through digitSelect values 0 to 3

	int val1= IRSensorReading & 0b0001; //sets to 0b000x
	int val2= IRSensorReading & 0b0010; //sets to 0b00x0
	int val3= IRSensorReading & 0b0100; //sets to 0b0x00
	int val4= IRSensorReading & 0b1000; //sets to 0bx000

	int value = 0;

	if (!val1){
		value = value + 1;
	}
	if (!val2){
		value = value + 10;
	}
	if (!val3){
		value = value + 100;
	}
	if (!val4){
		value = value + 1000;
	}
	SSD_update(digitSelect, value, 0);
	uart2_send_int32(val3);
    TIM2->SR &= ~TIM_SR_UIF; // Clear the update interrupt flag
  }
}


void IR_Init(void) {
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; // Enable GPIOB clock
	IR_SENSOR_PORT->MODER &= ~0xFF; // Set PB0 - PB3 as input (00)
}

void LineFollowing (void) {

    IRSensorReading = IR_SENSOR_PORT->IDR & 0x0F; // Read lower 4 bits for 4 IR sensors
	
    if ( IRSensorReading == 0b1111 ) { // All sensors see white
        PAUSE = true;
		servo3_angle_set(0);
		servo1_angle_set(0);
		

    } else if (IRSensorReading == 0b1001 ) { // in the middle
        PAUSE = false;
        FORWARD = true;
		servo3_angle_set(-5);
		servo1_angle_set(-7);
	}
	else if(IRSensorReading == 0b0000 && !Firstpassed) {
		FORWARD = true; 
		PAUSE = false;

		while (((IR_SENSOR_PORT->IDR & 0x0F) == 0b0000) && !PAUSE) {
        servo3_angle_set(-5);
        servo1_angle_set(-7);
    }
		Firstpassed = true;	
		uart2_send_string("Firstpoassed is true\r\n");
	}
	else if(IRSensorReading == 0b0000 && Firstpassed == true) {
		PAUSE = true; 
		FORWARD = false;
		servo3_angle_set(0);
		servo1_angle_set(0);
		Firstpassed = false;

    } else if (IRSensorReading == 0b0011 || IRSensorReading == 0b0111) { // Slightly left
        PAUSE = false;
        FORWARD = true;
		servo3_angle_set(-5);
		servo1_angle_set(-8);

    } else if (IRSensorReading == 0b1100 || IRSensorReading == 0b1110 ) { // Slightly right
        PAUSE = false;
        FORWARD = true;
		servo3_angle_set(-8);
		servo1_angle_set(-5);
	}
    // else if ( IRSensorReading == 0b0001) { // Sharply left
        //PAUSE = false;
        //FORWARD = true;
        //servo3_angle_set(-4);
		//servo1_angle_set(-9);

    //} else if ( IRSensorReading == 0b1000) { // Sharply right
       // PAUSE = false;
       // FORWARD = true;
       // servo3_angle_set(-9);
		// servo1_angle_set(-4);

    //else {
      // uart2_send_int32(IRSensorReading);
   //}
}

void SysTick_Handler(void) { 
	IRSensorReading = IR_SENSOR_PORT->IDR & 0x0F;
	if(!PAUSE) {
		LineFollowing();
	}
}


int main(void) {
	UART2_Init();
	PWM_Output_PC6_PC9_Init();
	uart2_send_string("CPEG222 Standard Servo Demo Program!\r\n");
	SSD_init();

	SysTick_Config(16000000/1000); 
	IR_Init();

	timer2_set(16, 500, 2); //1MHz, 1 tick == 1 microsecond, 500micros gives us .5ms


  // 5. Configure external interrupt for the button (GPIOC)
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; //ENABLES GPIOC
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable SYSCFG clock for EXTI
  GPIOC->MODER &= ~(3 << (13 * 2)); // Set BTN_PIN as input by clearing MODER bits
  EXTI->IMR |= (1 << 13);  // Unmask EXTI line 13
  EXTI->FTSR |= (1 << 13); // Trigger on falling edge
  SYSCFG->EXTICR[3] &= ~(0xF << (1 * 4)); // Clear EXTI13 bits
  SYSCFG->EXTICR[3] |= (2 << (1 * 4));    // Map EXTI13 to PC13
  NVIC_EnableIRQ(EXTI15_10_IRQn); // Enable EXTI line[15:10] interrupts in NVIC
  NVIC_SetPriority(EXTI15_10_IRQn, 3);    // Set priority for EXTI

	while (1) {
	}
	
}


