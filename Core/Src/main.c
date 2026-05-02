/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Smart SumoBot ARM con IoT - firmware completo para tu pinout actual
  *
  * PINOUT:
  * PA0  ADC1_IN0 Sharp
  * PA1  ADC1_IN1 Bateria
  * PA2  USART2_TX ESP8266_RX
  * PA3  USART2_RX ESP8266_TX
  * PA4  GPIO_EXTI4 ECHO HC-SR04
  * PA5  GPIO_Output TRIG HC-SR04
  * PA6  TIM3_CH1 PWM ENA Motor A
  * PA7  TIM3_CH2 PWM ENB Motor B
  * PA8  TIM1_CH1 PWM Servo
  * PA9  USART1_TX HC-05_RX
  * PA10 USART1_RX HC-05_TX
  * PA11 GPIO_EXTI11 Impacto
  * PB0  IN1 Motor A
  * PB1  IN2 Motor A
  * PB2  GPIO_Output libre
  * PB3/PB4/PB5 SPI1 demo
  * PB10/PB11 I2C2 OLED
  * PB12 IN3 Motor B
  * PB13 Sensor borde izquierdo
  * PB14 Sensor borde derecho
  * PB15 IN4 Motor B
  *
  * Recorte consciente: sin ADC corriente, sin LED RGB, sin buzzer.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c2;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
void Error_Handler(void);

/* USER CODE BEGIN 0 */
#define ADC_MAX                 4095UL
#define ADC_VREF_MV             3300UL
#define BAT_DIV_FACTOR_X100     300UL
#define BAT_LOW_MV              6800UL
#define OLED_ADDR               (0x3C << 1)
#define OLED_W                  128U
#define OLED_PAGES              8U
#define MOTOR_PWM_PERIOD        999U
#define SERVO_MIN_US            1000U
#define SERVO_CENTER_US         1500U
#define SERVO_MAX_US            2000U
#define LOOP_DELAY_MS           40U
#define IOT_PERIOD_TICKS        25U
#define BORDE_ACTIVO_EN_BAJO    1
#define IMPACTO_ACTIVO_EN_BAJO  1

#ifndef echo_Pin
#define echo_Pin GPIO_PIN_4
#define echo_GPIO_Port GPIOA
#endif
#ifndef TRIG_Pin
#define TRIG_Pin GPIO_PIN_5
#define TRIG_GPIO_Port GPIOA
#endif
#ifndef impacto_Pin
#define impacto_Pin GPIO_PIN_11
#define impacto_GPIO_Port GPIOA
#endif
#ifndef IN1_MOTOR_A_Pin
#define IN1_MOTOR_A_Pin GPIO_PIN_0
#define IN1_MOTOR_A_GPIO_Port GPIOB
#endif
#ifndef IN2_MOTOR_A_Pin
#define IN2_MOTOR_A_Pin GPIO_PIN_1
#define IN2_MOTOR_A_GPIO_Port GPIOB
#endif
#ifndef in3motorb_Pin
#define in3motorb_Pin GPIO_PIN_12
#define in3motorb_GPIO_Port GPIOB
#endif
#ifndef in4motorb_Pin
#define in4motorb_Pin GPIO_PIN_15
#define in4motorb_GPIO_Port GPIOB
#endif
#ifndef sensor_borde_iz_Pin
#define sensor_borde_iz_Pin GPIO_PIN_13
#define sensor_borde_iz_GPIO_Port GPIOB
#endif
#ifndef sensor_borde_der_Pin
#define sensor_borde_der_Pin GPIO_PIN_14
#define sensor_borde_der_GPIO_Port GPIOB
#endif

typedef enum { ESTADO_ESPERA=0, ESTADO_AUTONOMO, ESTADO_BLUETOOTH, ESTADO_VICTORIA, ESTADO_DERROTA, ESTADO_BAT_BAJA } EstadoRobot_t;
typedef enum { OLED_TECNICO=0, OLED_COMPETENCIA } ModoOLED_t;
typedef enum { CARA_NEUTRAL=0, CARA_LUCHA, CARA_DOLOR, CARA_CONCENTRACION, CARA_FELIZ, CARA_TRISTE } CaraRobot_t;

static volatile uint32_t echo_t0_us=0, echo_width_us=0;
static volatile uint8_t echo_waiting_fall=0, echo_ready=0;
static volatile uint8_t impacto_flag=0, bt_rx_byte=0, bt_cmd=0;

static EstadoRobot_t estado=ESTADO_ESPERA;
static ModoOLED_t modo_oled=OLED_TECNICO;
static CaraRobot_t cara=CARA_NEUTRAL;

static float distancia_us_cm=400.0f, distancia_sharp_cm=80.0f;
static uint32_t bateria_mv=0, loop_tick=0;
static uint8_t bat_baja=0, borde_izq=0, borde_der=0, bt_conectado=0;
static uint8_t oled_buf[OLED_W*OLED_PAGES];

static const uint8_t font5x7[][5]={
{0,0,0,0,0},{0,0,0x5F,0,0},{0,7,0,7,0},{0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,8,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0,5,3,0,0},
{0,0x1C,0x22,0x41,0},{0,0x41,0x22,0x1C,0},{0x14,8,0x3E,8,0x14},{8,8,0x3E,8,8},{0,0x50,0x30,0,0},{8,8,8,8,8},{0,0x60,0x60,0,0},{0x20,0x10,8,4,2},
{0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{1,0x71,9,5,3},
{0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1E},{0,0x36,0x36,0,0},{0,0x56,0x36,0,0},{8,0x14,0x22,0x41,0},{0x14,0x14,0x14,0x14,0x14},{0,0x41,0x22,0x14,8},{2,1,0x51,9,6},
{0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},{0x7F,0x49,0x49,0x49,0x41},{0x7F,9,9,9,1},{0x3E,0x41,0x49,0x49,0x7A},{0x7F,8,8,8,0x7F},
{0,0x41,0x7F,0x41,0},{0x20,0x40,0x41,0x3F,1},{0x7F,8,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},{0x7F,2,0x0C,2,0x7F},{0x7F,4,8,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},{0x7F,9,9,9,6},
{0x3E,0x41,0x51,0x21,0x5E},{0x7F,9,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},{1,1,0x7F,1,1},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,8,0x14,0x63},
{7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43}
};

static void DWT_Init(void){ CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk; DWT->CYCCNT=0; DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk; }
static uint32_t micros(void){ return DWT->CYCCNT/(SystemCoreClock/1000000UL); }
static void delay_us(uint32_t us){ uint32_t start=micros(); while((micros()-start)<us){} }

static uint32_t ADC_Read(uint32_t channel){
  ADC_ChannelConfTypeDef s={0};
  s.Channel=channel; s.Rank=ADC_REGULAR_RANK_1; s.SamplingTime=ADC_SAMPLETIME_55CYCLES_5;
  HAL_ADC_ConfigChannel(&hadc1,&s);
  HAL_ADC_Start(&hadc1);
  HAL_ADC_PollForConversion(&hadc1,20);
  uint32_t v=HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return v;
}

static float Sharp_ADC_To_CM(uint32_t adc){
  float v=((float)adc*3.3f)/4095.0f;
  if(v<0.15f) return 80.0f;
  float cm=27.86f/(v-0.10f);
  if(cm<10.0f) cm=10.0f;
  if(cm>80.0f) cm=80.0f;
  return cm;
}

static void Ultrasonido_Trigger(void){
  HAL_GPIO_WritePin(TRIG_GPIO_Port,TRIG_Pin,GPIO_PIN_RESET); delay_us(2);
  HAL_GPIO_WritePin(TRIG_GPIO_Port,TRIG_Pin,GPIO_PIN_SET); delay_us(10);
  HAL_GPIO_WritePin(TRIG_GPIO_Port,TRIG_Pin,GPIO_PIN_RESET);
}

static void Sensores_Update(void){
  uint32_t adc_sharp=ADC_Read(ADC_CHANNEL_0), adc_bat=ADC_Read(ADC_CHANNEL_1);
  distancia_sharp_cm=Sharp_ADC_To_CM(adc_sharp);
  uint32_t v_adc_mv=(adc_bat*ADC_VREF_MV)/ADC_MAX;
  bateria_mv=(v_adc_mv*BAT_DIV_FACTOR_X100)/100UL;
  bat_baja=(bateria_mv<BAT_LOW_MV)?1U:0U;
#if BORDE_ACTIVO_EN_BAJO
  borde_izq=(HAL_GPIO_ReadPin(sensor_borde_iz_GPIO_Port,sensor_borde_iz_Pin)==GPIO_PIN_RESET);
  borde_der=(HAL_GPIO_ReadPin(sensor_borde_der_GPIO_Port,sensor_borde_der_Pin)==GPIO_PIN_RESET);
#else
  borde_izq=(HAL_GPIO_ReadPin(sensor_borde_iz_GPIO_Port,sensor_borde_iz_Pin)==GPIO_PIN_SET);
  borde_der=(HAL_GPIO_ReadPin(sensor_borde_der_GPIO_Port,sensor_borde_der_Pin)==GPIO_PIN_SET);
#endif
  if(echo_ready){
    __disable_irq(); uint32_t w=echo_width_us; echo_ready=0; __enable_irq();
    distancia_us_cm=((float)w)/58.0f;
    if(distancia_us_cm<2.0f || distancia_us_cm>400.0f) distancia_us_cm=400.0f;
  }
}

static void Motor_SetPWM(uint8_t speed){
  if(speed>100) speed=100;
  uint32_t ccr=((uint32_t)speed*MOTOR_PWM_PERIOD)/100UL;
  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,ccr);
  __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,ccr);
}
static void Motor_Stop(void){
  HAL_GPIO_WritePin(IN1_MOTOR_A_GPIO_Port,IN1_MOTOR_A_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(IN2_MOTOR_A_GPIO_Port,IN2_MOTOR_A_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(in3motorb_GPIO_Port,in3motorb_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(in4motorb_GPIO_Port,in4motorb_Pin,GPIO_PIN_RESET);
  Motor_SetPWM(0);
}
static void Motor_Forward(uint8_t s){
  HAL_GPIO_WritePin(IN1_MOTOR_A_GPIO_Port,IN1_MOTOR_A_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(IN2_MOTOR_A_GPIO_Port,IN2_MOTOR_A_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(in3motorb_GPIO_Port,in3motorb_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(in4motorb_GPIO_Port,in4motorb_Pin,GPIO_PIN_RESET);
  Motor_SetPWM(s);
}
static void Motor_Backward(uint8_t s){
  HAL_GPIO_WritePin(IN1_MOTOR_A_GPIO_Port,IN1_MOTOR_A_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(IN2_MOTOR_A_GPIO_Port,IN2_MOTOR_A_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(in3motorb_GPIO_Port,in3motorb_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(in4motorb_GPIO_Port,in4motorb_Pin,GPIO_PIN_SET);
  Motor_SetPWM(s);
}
static void Motor_TurnLeft(uint8_t s){
  HAL_GPIO_WritePin(IN1_MOTOR_A_GPIO_Port,IN1_MOTOR_A_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(IN2_MOTOR_A_GPIO_Port,IN2_MOTOR_A_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(in3motorb_GPIO_Port,in3motorb_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(in4motorb_GPIO_Port,in4motorb_Pin,GPIO_PIN_RESET);
  Motor_SetPWM(s);
}
static void Motor_TurnRight(uint8_t s){
  HAL_GPIO_WritePin(IN1_MOTOR_A_GPIO_Port,IN1_MOTOR_A_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(IN2_MOTOR_A_GPIO_Port,IN2_MOTOR_A_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(in3motorb_GPIO_Port,in3motorb_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(in4motorb_GPIO_Port,in4motorb_Pin,GPIO_PIN_SET);
  Motor_SetPWM(s);
}

static void Servo_SetPulse(uint16_t us){ if(us<SERVO_MIN_US)us=SERVO_MIN_US; if(us>SERVO_MAX_US)us=SERVO_MAX_US; __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,us); }
static void Servo_Reposo(void){ Servo_SetPulse(SERVO_CENTER_US); }
static void Servo_Ataque(void){ Servo_SetPulse(SERVO_MIN_US); }
static void Servo_Levantar(void){ Servo_SetPulse(SERVO_MAX_US); }

static void OLED_Cmd(uint8_t c){ uint8_t d[2]={0x00,c}; HAL_I2C_Master_Transmit(&hi2c2,OLED_ADDR,d,2,20); }
static void OLED_Data(uint8_t *data,uint16_t len){
  uint8_t temp[17]; temp[0]=0x40;
  while(len){ uint16_t chunk=(len>16)?16:len; memcpy(&temp[1],data,chunk); HAL_I2C_Master_Transmit(&hi2c2,OLED_ADDR,temp,chunk+1,50); data+=chunk; len-=chunk; }
}
static void OLED_Flush(void){ for(uint8_t p=0;p<OLED_PAGES;p++){ OLED_Cmd(0xB0|p); OLED_Cmd(0x00); OLED_Cmd(0x10); OLED_Data(&oled_buf[p*OLED_W],OLED_W); } }
static void OLED_Clear(void){ memset(oled_buf,0,sizeof(oled_buf)); OLED_Flush(); }
static void OLED_Init(void){
  HAL_Delay(100);
  const uint8_t seq[]={0xAE,0x20,0x00,0xB0,0xC8,0x00,0x10,0x40,0x81,0x7F,0xA1,0xA6,0xA8,0x3F,0xA4,0xD3,0x00,0xD5,0x80,0xD9,0xF1,0xDA,0x12,0xDB,0x40,0x8D,0x14,0xAF};
  for(uint16_t i=0;i<sizeof(seq);i++) OLED_Cmd(seq[i]);
}
static void OLED_PutChar(uint8_t col,uint8_t page,char c){
  if(page>=OLED_PAGES || col>=OLED_W-6) return;
  if(c>='a'&&c<='z') c-=32;
  if(c<32||c>90) c=' ';
  const uint8_t *g=font5x7[c-32]; uint16_t off=page*OLED_W+col;
  for(uint8_t i=0;i<5;i++) oled_buf[off+i]=g[i]; oled_buf[off+5]=0;
}
static void OLED_Print(uint8_t col,uint8_t page,const char*s){ while(*s && col<OLED_W-6){ OLED_PutChar(col,page,*s++); col+=6; } }
static void OLED_Tecnico(void){
  char line[24]; memset(oled_buf,0,sizeof(oled_buf));
  OLED_Print(0,0,"SMART SUMOBOT");
  snprintf(line,sizeof(line),"US:%3.0f SH:%3.0f",distancia_us_cm,distancia_sharp_cm); OLED_Print(0,1,line);
  snprintf(line,sizeof(line),"BAT:%lumV",(unsigned long)bateria_mv); OLED_Print(0,2,line);
  snprintf(line,sizeof(line),"IR:%u%u IMP:%u",borde_izq,borde_der,impacto_flag); OLED_Print(0,3,line);
  snprintf(line,sizeof(line),"EST:%u BT:%u",(unsigned)estado,(unsigned)bt_conectado); OLED_Print(0,4,line);
  OLED_Print(0,5,"A/S:AUTO B:BT"); OLED_Print(0,6,"W/S/Q/D/P MOV"); OLED_Print(0,7,"ESP8266 JSON");
  OLED_Flush();
}
static void OLED_Cara(CaraRobot_t c){
  memset(oled_buf,0,sizeof(oled_buf));
  for(uint8_t i=30;i<47;i++){ oled_buf[2*OLED_W+i]=0xFF; oled_buf[3*OLED_W+i]=0xFF; }
  for(uint8_t i=82;i<99;i++){ oled_buf[2*OLED_W+i]=0xFF; oled_buf[3*OLED_W+i]=0xFF; }
  switch(c){
    case CARA_NEUTRAL: for(uint8_t i=42;i<88;i++) oled_buf[5*OLED_W+i]=0x18; break;
    case CARA_LUCHA: for(uint8_t i=28;i<50;i++) oled_buf[1*OLED_W+i]=(i<39)?0x80:0x01; for(uint8_t i=80;i<102;i++) oled_buf[1*OLED_W+i]=(i<91)?0x01:0x80; for(uint8_t i=42;i<88;i++) oled_buf[5*OLED_W+i]=0x3C; break;
    case CARA_DOLOR: for(uint8_t i=30;i<47;i++){oled_buf[2*OLED_W+i]=0x3C;oled_buf[3*OLED_W+i]=0;} for(uint8_t i=82;i<99;i++){oled_buf[2*OLED_W+i]=0x3C;oled_buf[3*OLED_W+i]=0;} for(uint8_t i=40;i<90;i++) oled_buf[5*OLED_W+i]=(i<65)?0x08:0x30; break;
    case CARA_CONCENTRACION: for(uint8_t i=35;i<53;i++) oled_buf[1*OLED_W+i]=0xF0; for(uint8_t i=75;i<93;i++) oled_buf[1*OLED_W+i]=0xF0; for(uint8_t i=44;i<84;i++) oled_buf[5*OLED_W+i]=0x08; break;
    case CARA_FELIZ: for(uint8_t i=34;i<94;i++){ uint8_t y=(i<64)?(uint8_t)((64-i)/8):(uint8_t)((i-64)/8); if(y<8) oled_buf[5*OLED_W+i]=(1U<<y);} break;
    case CARA_TRISTE: for(uint8_t i=34;i<94;i++){ uint8_t y=(i<64)?(uint8_t)((64-i)/8):(uint8_t)((i-64)/8); if(y<8) oled_buf[6*OLED_W+i]=(0x80U>>y);} break;
  }
  OLED_Flush();
}
static void OLED_Update(void){ if(modo_oled==OLED_TECNICO) OLED_Tecnico(); else OLED_Cara(cara); }

static void FSM_Autonomo(void){
  cara=CARA_CONCENTRACION;
  if(borde_izq||borde_der){ Motor_Backward(70); HAL_Delay(250); if(borde_izq) Motor_TurnRight(70); else Motor_TurnLeft(70); HAL_Delay(200); return; }
  float d=(distancia_us_cm<350.0f)?distancia_us_cm:distancia_sharp_cm;
  if(d<10.0f){ Servo_Ataque(); Motor_Forward(100); cara=CARA_LUCHA; }
  else if(d<25.0f){ Servo_Ataque(); Motor_Forward(80); cara=CARA_LUCHA; }
  else if(d<60.0f){ Servo_Reposo(); Motor_Forward(55); }
  else { Servo_Reposo(); Motor_TurnLeft(45); }
}
static void FSM_Bluetooth(void){
  cara=CARA_NEUTRAL;
  switch(bt_cmd){
    case 'W': Motor_Forward(75); bt_cmd=0; break;
    case 'S': Motor_Backward(75); bt_cmd=0; break;
    case 'Q': Motor_TurnLeft(65); bt_cmd=0; break;
    case 'D': Motor_TurnRight(65); bt_cmd=0; break;
    case 'P': Motor_Stop(); bt_cmd=0; break;
    case 'K': Servo_Ataque(); bt_cmd=0; break;
    case 'U': Servo_Levantar(); bt_cmd=0; break;
    case 'R': Servo_Reposo(); bt_cmd=0; break;
    case 'T': modo_oled=(modo_oled==OLED_TECNICO)?OLED_COMPETENCIA:OLED_TECNICO; bt_cmd=0; break;
    case 'V': estado=ESTADO_VICTORIA; bt_cmd=0; break;
    case 'L': estado=ESTADO_DERROTA; bt_cmd=0; break;
    default: break;
  }
}
static void FSM_Run(void){
  if(bat_baja){ estado=ESTADO_BAT_BAJA; Motor_Stop(); cara=CARA_DOLOR; return; }
  switch(estado){
    case ESTADO_ESPERA: Motor_Stop(); Servo_Reposo(); cara=CARA_NEUTRAL; if(bt_cmd=='A'||bt_cmd=='S'){bt_cmd=0; estado=ESTADO_AUTONOMO;} else if(bt_cmd=='B'){bt_cmd=0; estado=ESTADO_BLUETOOTH;} break;
    case ESTADO_AUTONOMO: FSM_Autonomo(); if(bt_cmd=='X'){bt_cmd=0; estado=ESTADO_ESPERA;} else if(bt_cmd=='B'){bt_cmd=0; estado=ESTADO_BLUETOOTH;} break;
    case ESTADO_BLUETOOTH: FSM_Bluetooth(); if(bt_cmd=='X'){bt_cmd=0; estado=ESTADO_ESPERA;} else if(bt_cmd=='A'){bt_cmd=0; estado=ESTADO_AUTONOMO;} break;
    case ESTADO_VICTORIA: Motor_Stop(); cara=CARA_FELIZ; HAL_Delay(800); estado=ESTADO_ESPERA; break;
    case ESTADO_DERROTA: Motor_Stop(); cara=CARA_TRISTE; HAL_Delay(800); estado=ESTADO_ESPERA; break;
    case ESTADO_BAT_BAJA: Motor_Stop(); if(!bat_baja) estado=ESTADO_ESPERA; break;
    default: estado=ESTADO_ESPERA; break;
  }
}
static void IoT_SendJSON(void){
  char json[180];
  snprintf(json,sizeof(json),"{\"estado\":%u,\"us\":%.1f,\"sharp\":%.1f,\"bat\":%lu,\"ir_l\":%u,\"ir_r\":%u,\"impacto\":%u}\r\n",(unsigned)estado,distancia_us_cm,distancia_sharp_cm,(unsigned long)bateria_mv,borde_izq,borde_der,impacto_flag);
  HAL_UART_Transmit(&huart2,(uint8_t*)json,strlen(json),100);
}
static void SPI_Demo(void){ uint8_t tx=0xAA, rx=0; HAL_SPI_TransmitReceive(&hspi1,&tx,&rx,1,10); }

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
  if(GPIO_Pin==echo_Pin){
    GPIO_PinState s=HAL_GPIO_ReadPin(echo_GPIO_Port,echo_Pin); uint32_t now=micros();
    if(s==GPIO_PIN_SET){ echo_t0_us=now; echo_waiting_fall=1; }
    else if(echo_waiting_fall){ echo_width_us=now-echo_t0_us; echo_ready=1; echo_waiting_fall=0; }
  }
  if(GPIO_Pin==impacto_Pin){ impacto_flag=1; cara=CARA_DOLOR; }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
  if(huart->Instance==USART1){
    uint8_t b=bt_rx_byte; if(b>='a'&&b<='z') b-=32;
    const char *valid="WSDQPUKRABXLVT";
    for(uint8_t i=0; valid[i]; i++){ if(b==(uint8_t)valid[i]){ bt_cmd=b; bt_conectado=1; break; } }
    HAL_UART_Receive_IT(&huart1,(uint8_t*)&bt_rx_byte,1);
  }
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  DWT_Init();
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
  HAL_UART_Receive_IT(&huart1,(uint8_t*)&bt_rx_byte,1);
  OLED_Init();
  OLED_Clear();
  Motor_Stop();
  Servo_Reposo();
  SPI_Demo();
  /* USER CODE END 2 */

  while (1)
  {
    Ultrasonido_Trigger();
    HAL_Delay(25);
    Sensores_Update();

    if(impacto_flag){
      cara=CARA_DOLOR;
      if((loop_tick%10U)==0U) impacto_flag=0;
    }

    FSM_Run();
    OLED_Update();

    if((loop_tick%IOT_PERIOD_TICKS)==0U) IoT_SendJSON();

    loop_tick++;
    HAL_Delay(LOOP_DELAY_MS);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct={0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct={0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit={0};

  RCC_OscInitStruct.OscillatorType=RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState=RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState=RCC_PLL_NONE;
  if(HAL_RCC_OscConfig(&RCC_OscInitStruct)!=HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource=RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider=RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider=RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider=RCC_HCLK_DIV1;
  if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct,FLASH_LATENCY_0)!=HAL_OK) Error_Handler();

  PeriphClkInit.PeriphClockSelection=RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection=RCC_ADCPCLK2_DIV2;
  if(HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit)!=HAL_OK) Error_Handler();
  SystemCoreClockUpdate();
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig={0};
  hadc1.Instance=ADC1;
  hadc1.Init.ScanConvMode=ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode=DISABLE;
  hadc1.Init.DiscontinuousConvMode=DISABLE;
  hadc1.Init.ExternalTrigConv=ADC_SOFTWARE_START;
  hadc1.Init.DataAlign=ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion=1;
  if(HAL_ADC_Init(&hadc1)!=HAL_OK) Error_Handler();

  sConfig.Channel=ADC_CHANNEL_0;
  sConfig.Rank=ADC_REGULAR_RANK_1;
  sConfig.SamplingTime=ADC_SAMPLETIME_55CYCLES_5;
  if(HAL_ADC_ConfigChannel(&hadc1,&sConfig)!=HAL_OK) Error_Handler();
}

static void MX_I2C2_Init(void)
{
  hi2c2.Instance=I2C2;
  hi2c2.Init.ClockSpeed=100000;
  hi2c2.Init.DutyCycle=I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1=0;
  hi2c2.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2=0;
  hi2c2.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
  if(HAL_I2C_Init(&hi2c2)!=HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
  hspi1.Instance=SPI1;
  hspi1.Init.Mode=SPI_MODE_MASTER;
  hspi1.Init.Direction=SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize=SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity=SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase=SPI_PHASE_1EDGE;
  hspi1.Init.NSS=SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit=SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode=SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation=SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial=10;
  if(HAL_SPI_Init(&hspi1)!=HAL_OK) Error_Handler();
}

static void MX_TIM1_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC={0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig={0};

  htim1.Instance=TIM1;
  htim1.Init.Prescaler=7;          /* HSI 8 MHz -> 1 us */
  htim1.Init.CounterMode=TIM_COUNTERMODE_UP;
  htim1.Init.Period=19999;         /* 20 ms -> 50 Hz */
  htim1.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter=0;
  htim1.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;
  if(HAL_TIM_PWM_Init(&htim1)!=HAL_OK) Error_Handler();

  sConfigOC.OCMode=TIM_OCMODE_PWM1;
  sConfigOC.Pulse=SERVO_CENTER_US;
  sConfigOC.OCPolarity=TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity=TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode=TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState=TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState=TIM_OCNIDLESTATE_RESET;
  if(HAL_TIM_PWM_ConfigChannel(&htim1,&sConfigOC,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();

  sBreakDeadTimeConfig.OffStateRunMode=TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode=TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel=TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime=0;
  sBreakDeadTimeConfig.BreakState=TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity=TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput=TIM_AUTOMATICOUTPUT_DISABLE;
  if(HAL_TIMEx_ConfigBreakDeadTime(&htim1,&sBreakDeadTimeConfig)!=HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM3_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig={0};
  TIM_OC_InitTypeDef sConfigOC={0};

  htim3.Instance=TIM3;
  htim3.Init.Prescaler=7;          /* HSI 8 MHz -> 1 us */
  htim3.Init.CounterMode=TIM_COUNTERMODE_UP;
  htim3.Init.Period=MOTOR_PWM_PERIOD; /* 1 kHz */
  htim3.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_DISABLE;
  if(HAL_TIM_PWM_Init(&htim3)!=HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger=TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode=TIM_MASTERSLAVEMODE_DISABLE;
  if(HAL_TIMEx_MasterConfigSynchronization(&htim3,&sMasterConfig)!=HAL_OK) Error_Handler();

  sConfigOC.OCMode=TIM_OCMODE_PWM1;
  sConfigOC.Pulse=0;
  sConfigOC.OCPolarity=TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode=TIM_OCFAST_DISABLE;
  if(HAL_TIM_PWM_ConfigChannel(&htim3,&sConfigOC,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();
  if(HAL_TIM_PWM_ConfigChannel(&htim3,&sConfigOC,TIM_CHANNEL_2)!=HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim3);
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance=USART1;
  huart1.Init.BaudRate=9600;
  huart1.Init.WordLength=UART_WORDLENGTH_8B;
  huart1.Init.StopBits=UART_STOPBITS_1;
  huart1.Init.Parity=UART_PARITY_NONE;
  huart1.Init.Mode=UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl=UART_HWCONTROL_NONE;
  huart1.Init.OverSampling=UART_OVERSAMPLING_16;
  if(HAL_UART_Init(&huart1)!=HAL_OK) Error_Handler();
  HAL_NVIC_SetPriority(USART1_IRQn,3,0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance=USART2;
  huart2.Init.BaudRate=115200;
  huart2.Init.WordLength=UART_WORDLENGTH_8B;
  huart2.Init.StopBits=UART_STOPBITS_1;
  huart2.Init.Parity=UART_PARITY_NONE;
  huart2.Init.Mode=UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl=UART_HWCONTROL_NONE;
  huart2.Init.OverSampling=UART_OVERSAMPLING_16;
  if(HAL_UART_Init(&huart2)!=HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct={0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(TRIG_GPIO_Port,TRIG_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB,IN1_MOTOR_A_Pin|IN2_MOTOR_A_Pin|GPIO_PIN_2|in3motorb_Pin|in4motorb_Pin,GPIO_PIN_RESET);

  GPIO_InitStruct.Pin=echo_Pin;
  GPIO_InitStruct.Mode=GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull=GPIO_NOPULL;
  HAL_GPIO_Init(echo_GPIO_Port,&GPIO_InitStruct);

  GPIO_InitStruct.Pin=impacto_Pin;
#if IMPACTO_ACTIVO_EN_BAJO
  GPIO_InitStruct.Mode=GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull=GPIO_PULLUP;
#else
  GPIO_InitStruct.Mode=GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull=GPIO_NOPULL;
#endif
  HAL_GPIO_Init(impacto_GPIO_Port,&GPIO_InitStruct);

  GPIO_InitStruct.Pin=TRIG_Pin;
  GPIO_InitStruct.Mode=GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull=GPIO_NOPULL;
  GPIO_InitStruct.Speed=GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TRIG_GPIO_Port,&GPIO_InitStruct);

  GPIO_InitStruct.Pin=IN1_MOTOR_A_Pin|IN2_MOTOR_A_Pin|GPIO_PIN_2|in3motorb_Pin|in4motorb_Pin;
  GPIO_InitStruct.Mode=GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull=GPIO_NOPULL;
  GPIO_InitStruct.Speed=GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB,&GPIO_InitStruct);

  GPIO_InitStruct.Pin=sensor_borde_iz_Pin|sensor_borde_der_Pin;
  GPIO_InitStruct.Mode=GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull=GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB,&GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI4_IRQn,2,0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn,3,0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void Error_Handler(void)
{
  __disable_irq();
  while(1){}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line){}
#endif
