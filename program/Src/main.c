
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_hal.h"
#include "mb.h"
#include "mbport.h"
#include "mt_port.h"
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */
#define SETPIN          1U
#define RESETPIN        0U

#define Prem_ON          0U //разрешения, приходящие через опторазвязку (инвертированный сигнал)
#define Prem_OFF         1U

#define Agr_On          1U
#define Agr_Off         0U

//дерективы записи ШИМ в канал таймера соответствующий агрегату
#define PWM_STG(x)  TIM2->CCR1 = x
#define PWM_PV(x)   TIM2->CCR2 = x
#define PWM_PN(x)   TIM2->CCR3 = x
#define PWM_NP(x)   TIM2->CCR4 = x
#define PWM_VO(x)   TIM3->CCR1 = x

#define UstPWMSTG       1500 //деректива уставки по максимальному сигналу СТГ
#define Pm_fact_norm    300  //деректива уставки давления масла в тракте двигателя

#define SectorFlash_5   0x08020000u  //Один сектор 128 кбайта или 8000 полуслов 16 бит
#define SectorFlash_6   0x08040000u
#define SectorFlash_7   0x08060000u
/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
CAN_FilterTypeDef sFilterConfig_0;
CAN_FilterTypeDef sFilterConfig_1;
TIM_HandleTypeDef htim9;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM9_Init(void);
static void MX_USART1_UART_Init(void);
uint8_t ReadPin_C(uint8_t bit);
void SetPin_C(uint8_t bit, uint8_t status);
void TIM2_Init(void);
void TIM3_Init(void);
void TIM4_Init(void);
uint8_t TIM4_CallBack(void);
void TIM5_Init(void);
uint8_t TIM5_CallBack(void);
void TIM7_Init(void);
void TIM17_Start(uint16_t interval_ms);
uint8_t TIM7_CallBack(void);
void ADC1_Init();
uint16_t ReadADC1_channel0();
float PID(uint16_t input, uint16_t setpoint, uint16_t pKp,  uint16_t pKd, uint16_t pKi ,uint16_t min, uint16_t max, uint16_t I_max, uint16_t I_min, float dt);
void Flash_Write(uint32_t StartSectorAddress, uint8_t Sector, uint16_t* Data, uint16_t quntity);
void Flash_Read(uint32_t StartSectorAddress, uint16_t* Data, uint16_t number_of_words);
/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
#define QuntityFilterRUD    20
static uint16_t CounterFilterRUD=0;
static uint16_t ArrayADC_RUD[QuntityFilterRUD];
static uint16_t RUD=0, RUD_fact=0;
static uint8_t TxData[8] = {
    0xFF,0x00,0xFF,0xFF,0x00,0xFF,0xFF,0xFF
};//буфер для передачи в can
static uint8_t RxData[8] = {
    0,0,0,0,0,0,0,0
};//буфер для получения из can
uint32_t u_TxMailbox = 0;
uint8_t status_button_start_callback=0;//помогает последовательно по таймеру выполнять события
uint8_t counterCallBack_timeExpectation=0;
#define MaxtimeExpectation  4U //100ms*4=400ms
static uint8_t FLAG_Successful_Launch=0;
uint16_t PressureOil_ust=301, PressureOil_fact=301;//давление масла в тракте двигателя, берем из CAN
uint16_t PID_Kp=1,  PID_Kd=0, PID_Ki=0 ,PID_min=1000, PID_max=2200, PID_maxI=0, PID_minI=0;
static float PreError=0, Integral=0, Derevative=0;
typedef enum //номера нужны для чтения разрешающего сигнала от тумблеров
{
    AGR_PN   =   1,
    AGR_PV   =   2,
    AGR_NP   =   3,
    AGR_VO   =   4,
    AGR_STG  =   9,
    
} Agregate_Name; //обращение к портам input для чтения разрешений агрегатов
uint16_t SetPWM_agr(Agregate_Name name, uint16_t setPWM);//функция установки pwm агрегату, если разрешено

#define ModBusBaudRate	115200
#define ModBusAddress	10
#define REG_ADRESS_INPUT_START	1 //НАЧАЛЬНЫЙ АДРЕСС РЕГИСТРОВ
#define REG_INPUT_NUMBER_REGS	30 //КОЛИЧЕСВТО РЕГИСТРОВ
static USHORT usRegAdressInputStart = REG_ADRESS_INPUT_START;
static USHORT usRegAnalog[REG_INPUT_NUMBER_REGS]={0};
    /*[0]=Текущее значение потенциометра в битах
    *[1]=Верхняя уставка потенциометра в битах соответствует 100% РУД
    *[2]=Нижняя уставка потенциометра в битах соответствует 0% РУД
    *[3]=PID out
    *[4]=Значение PWM сигнала к контроллеру НП
    *[5]=KP
    *[6]=KI//315
    *[7]=KD
    *[8]=PID_min
    *[9]=PID_max
    *[10]=Integral_min
    *[11]=Integral_max
    *[12]=PWM PN
    *[13]=PWM PV
    *[14]=PWM NP
    *[15]=PWM VO
    *[16]=Значение Pm
    *[17]=Время ожидания давления, сек
    *[18]=Уставка ШИМ НП без ПИД
    *[19]=Разрешение работы ПИД
    *[20]=PWM STG 
    *[21]
    *[22]=Время нарастания ШИП СТГ
    *[23]=Время ожидания запуска, сек
    *...
    *[29]=Функция сохранить
    */
/* USER CODE END 0 */

static uint16_t DataFalshMemory[REG_INPUT_NUMBER_REGS];
static uint16_t TimeWorkNP=0;//Переменная для запоминания установки времени работы маслонасоса когда без ПИД
int main(void)
{
  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  SetPin_C(5, 1); //Лампа off
  SetPin_C(7, 1); //Разреш. реле off
  MX_USART1_UART_Init();
  MX_CAN1_Init();
  MX_TIM9_Init();
  TIM2_Init();
  TIM3_Init();
  TIM4_Init();
  TIM5_Init();

  ADC1_Init();

  TxHeader.StdId = 0;
  TxHeader.ExtId = 0x0CF00331;//расширенный идентификатор для передачи педали акселерометра
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.IDE = CAN_ID_EXT;
  TxHeader.DLC = 8;
  //TxHeader.TransmitGlobalTime = 0;
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE);
  
  Flash_Read(SectorFlash_7, DataFalshMemory, REG_INPUT_NUMBER_REGS);
  for(uint16_t i=0; i<REG_INPUT_NUMBER_REGS; i++)
  {
      usRegAnalog[i]=DataFalshMemory[i];
  }
  //Пересылка структур с настройками для ModBus
  MT_PORT_SetTimerModule(&htim9);
  MT_PORT_SetUartModule(&huart1);
  eMBErrorCode eStatus;
  eStatus = eMBInit(MB_RTU, (UCHAR)ModBusAddress, 0, ModBusBaudRate, MB_PAR_NONE); //Инициализаия modBus
  //eStatus = eMBInit(MB_RTU, 1, 0, 115200, MB_PAR_NONE); //Инициализаия modBus
  eStatus = eMBEnable();
  if (eStatus != MB_ENOERR)
  {
    // Error handling
  }
  PWM_STG(800);
  PWM_NP(800);
  PWM_PN(800);
  PWM_PV(800);
  PWM_VO(800);
  TIM7_Init();
  SetPin_C(5, 0); //Лампа on
  
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      eMBPoll();
  }
  /* USER CODE END 3 */

}
void Flash_Write(uint32_t StartSectorAddress, uint8_t Sector, uint16_t* Data, uint16_t quntity)
{
    
    HAL_FLASH_Unlock(); //Разблокируем доступ для работы с памятью.
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t SectorError;
    EraseInitStruct.TypeErase   = FLASH_TYPEERASE_SECTORS;
    EraseInitStruct.Sector      = Sector;
    EraseInitStruct.NbSectors   = 1;
    EraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) != HAL_OK)
    {
        // Обработка ошибки стирания
        HAL_FLASH_Lock();
        return;
    }
    for (int i = 0; i < quntity; i++)
    {
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, StartSectorAddress, Data[i]);
        StartSectorAddress += 2; // Переходим к следующему адресу (4 байта для слова)
    }
    HAL_FLASH_Lock();
}

void Flash_Read(uint32_t StartSectorAddress, uint16_t* Data, uint16_t number_of_words)
{
    volatile uint16_t DataBuffer=0;
    for (uint16_t i = 0; i<number_of_words; i++)
    {
        Data[i]= *(volatile uint16_t *)StartSectorAddress;
        StartSectorAddress += 2;
    }
}
uint8_t TIM7_CallBack()//Функция обработки таймера алгоритмов включения агрегатов - 100мс
{
    PWM_PN(SetPWM_agr(AGR_PN, 2200));//включает помпу сразу, как включается питание и тумблер помпы
    
  if(ReadPin_C(0)==Prem_ON) //Нажата кнопкка пуск
  {
      switch(status_button_start_callback)
      {
          case 0: 
          {   
              if(FLAG_Successful_Launch==0)
              {
                  //кнопка наджата, ждем 100мс для антидребезга
                 status_button_start_callback=1; 
              }
              
          }break;
          case 1:   
          {
             SetPin_C(7, 0); //Разреш. реле on                         
             PWM_VO(SetPWM_agr(AGR_VO, 2200));//воздухооттделитель на макс
             counterCallBack_timeExpectation+=1;
             if(counterCallBack_timeExpectation>=MaxtimeExpectation)
             {
                 //ждем 400мс
                counterCallBack_timeExpectation=0;
                status_button_start_callback=3;//2 
             }

          }break;
          /*case 2:
          {
             PWM_PN(SetPWM_agr(AGR_PN, 2200));
             counterCallBack_timeExpectation+=1;
             if(counterCallBack_timeExpectation>=MaxtimeExpectation)
             {
                counterCallBack_timeExpectation=0;
                status_button_start_callback=3; 
             }
          }break;*/
          case 3:
          {
              PWM_PV(SetPWM_agr(AGR_PV, 2200));
              counterCallBack_timeExpectation+=1;
              if(counterCallBack_timeExpectation>=MaxtimeExpectation)
              {
                  counterCallBack_timeExpectation=0;
                  status_button_start_callback=4; 
              }
          }break;
          case 4:
          {
              uint16_t MaxTime=MaxtimeExpectation;
              //уставка максла 300кПа задаем значение//?
             if(ReadPin_C(8)==Prem_ON && usRegAnalog[19]==1)
             {
                 //если зажигание включено, то выставляем уставку для пид
                usRegAnalog[3]=Pm_fact_norm; //выдаем уставку по маслу на ПИД
             }
             else
             {
                //если зажигание выкл, просто ставим 1200 сигнал контроллеру
                PWM_NP(SetPWM_agr(AGR_NP, usRegAnalog[18]));
                if(ReadPin_C(AGR_STG)==Agr_On)
                {
                    MaxTime=usRegAnalog[17]*10;// 10сек/0.05сек=200
                }  
             }
             
             counterCallBack_timeExpectation+=1;
             if(counterCallBack_timeExpectation>=MaxTime)
             {
                 //ждем 400мс
                //usRegAnalog[17]=MaxTime;
                counterCallBack_timeExpectation=0;
                status_button_start_callback=5; 
             }
          }break;
          case 5:
          {
              if(ReadPin_C(AGR_STG)==Agr_On)
              {
                  uint16_t TimeStart = usRegAnalog[22]*10;
                  //здесь будет обработка стг
                  if(ReadPin_C(8)==Prem_ON)//читаем включено ли зажигание
                  {
                      if(usRegAnalog[16]>=(Pm_fact_norm*0.9))
                      {
                            // 2сек/0.1сек=20
                            counterCallBack_timeExpectation+=1;
                            uint16_t stgPWM=800+counterCallBack_timeExpectation*(UstPWMSTG-800)/(usRegAnalog[22]*10);
                            if(stgPWM>UstPWMSTG)
                            {
                                stgPWM=UstPWMSTG;
                            }
                            if(usRegAnalog[20]>=UstPWMSTG)
                            {
                                //Если у нас холодная прокрутка и в этот кейс попадает каждый период работы, чтобы не сбрасывать сигнал
                                stgPWM = UstPWMSTG;
                            }
                            PWM_STG(SetPWM_agr(AGR_STG, stgPWM));
                            if(counterCallBack_timeExpectation>TimeStart)//за 20 раз таймер дойдет до 2х секунд, которые требуются для плавного запуска
                            {
                                counterCallBack_timeExpectation=0;
                                status_button_start_callback=6;
                            }
                      }
                  }
                  else
                  {
                      if(usRegAnalog[14]>=1000)
                      {
                            // 2сек/0.05сек=40
                            counterCallBack_timeExpectation+=1;
                            //uint16_t stgPWM=counterCallBack_timeExpectation*(UstPWMSTG-800)/40+800;
                            uint16_t stgPWM=800+counterCallBack_timeExpectation*(UstPWMSTG-800)/(usRegAnalog[22]*10);
                            if(stgPWM>UstPWMSTG)
                            {
                                stgPWM=UstPWMSTG;
                            }
                            if(usRegAnalog[20]>=UstPWMSTG)
                            {
                                //Если у нас холодная прокрутка и в этот кейс попадает каждый период работы, чтобы не сбрасывать сигнал
                                stgPWM = UstPWMSTG;
                            }
                            PWM_STG(SetPWM_agr(AGR_STG, stgPWM));
                            if(counterCallBack_timeExpectation>TimeStart)//за 20 раз таймер дойдет до 2х секунд, которые требуются для плавного запуска
                            {
                                counterCallBack_timeExpectation=0;
                                status_button_start_callback=6;
                            }
                      }
                  }
              }
              else
              {
                  status_button_start_callback=0;
              }
          }break;
          case 6:
          {
              uint16_t Time = usRegAnalog[23]*10;//время ожидания
              if(ReadPin_C(8)==Prem_ON)  
              {   //если включено зажигание
                  counterCallBack_timeExpectation+=1;
                  if(counterCallBack_timeExpectation>Time)//за 100 раз таймер дойдет до 10х секунд, которые требуются для отработки запуска
                  {                   
                      counterCallBack_timeExpectation=0;
                      status_button_start_callback=0;//возвращаемся в начальную позицию для вкл агргатов
                     //если зажигание вкл. то считается что мотор за 5 сек запустился
                     FLAG_Successful_Launch=1;
                     SetPin_C(5, 1); //Лампа off 
                     SetPin_C(7, 1); //Разреш реле off 
                     PWM_STG(SetPWM_agr(AGR_STG, 2200)); //ручку генератора на максимум
                                                   
                  }
              }

              //status_button_start_callback=0;

          }break;
          
      }     
  }
  else
  {
      if(status_button_start_callback!=0)
      {
          uint16_t Time = usRegAnalog[21]*10;//время ожидания после неудачного запуска
          //если кнопка отпущена была в момент выполнения алгоритма запуска
          status_button_start_callback = 0xFF; //выставляем статус включения агрегатов в ошибку
          FLAG_Successful_Launch=0; //флаг запуска "не запуск"
          SetPin_C(7, 1); //Разрш реле off
          SetPin_C(5, 1); //Лампа off
          counterCallBack_timeExpectation+=1;
          if(counterCallBack_timeExpectation>Time)//за 100 раз таймер дойдет до 5х секунд для разрешения очередного включения
          {
              //ожидаем 5 секунд
              counterCallBack_timeExpectation=0;
              status_button_start_callback=0;//возврат в исходное состояние
              SetPin_C(5, 0); //Лампа on
              
          }
      }
      
      if(FLAG_Successful_Launch==0)
      {
        //если не выставлен флаг о запуске и не нажата кнопка то все сервосигналы в 800
          PWM_STG(SetPWM_agr(AGR_STG, 800));
          //PWM_PN(SetPWM_agr(AGR_PN, 800));
          PWM_PV(SetPWM_agr(AGR_PV, 800));
          PWM_NP(SetPWM_agr(AGR_NP, 800));
          usRegAnalog[3]=0;//уставка по давлению масла тоже в 0
          PWM_VO(SetPWM_agr(AGR_VO, 800));
      }
      else if(FLAG_Successful_Launch==1)
      {

          if(ReadPin_C(8)==Prem_OFF)
          {
              //если после успешного запуска выключили зажигание
              PWM_STG(SetPWM_agr(AGR_STG, 800));
              //PWM_PN(SetPWM_agr(AGR_PN, 800));
              PWM_PV(SetPWM_agr(AGR_PV, 800));
              PWM_NP(SetPWM_agr(AGR_NP, 800));
              PWM_VO(SetPWM_agr(AGR_VO, 800));
              FLAG_Successful_Launch=0;//установим флаг, что зажигание выключили, значит работа двигателя завершена
              status_button_start_callback=0;//возврат в исходное состояние
          }
          else
          {
              //PWM_STG(SetPWM_agr(AGR_STG, 2200));              
              //PWM_PN(SetPWM_agr(AGR_PN, 2200));
              PWM_PV(SetPWM_agr(AGR_PV, 2200));
              //PWM_NP(SetPWM_agr(AGR_NP, 2200));
              PWM_VO(SetPWM_agr(AGR_VO, 2200));
          }
      }
          
  }
   return 0; 
}
float PID(uint16_t input, uint16_t setpoint, uint16_t pKp,  uint16_t pKd, uint16_t pKi ,uint16_t min, uint16_t max, uint16_t I_max, uint16_t I_min, float dt)
{
    float error=0;

	float P=0.f;
	float I=0.f;
	float D=0.f;
	float out=0;
    float Kp=(float)(pKp/100.f);
    float Kd=(float)(pKd/100.f);
    float Ki=(float)(pKi/100.f);
    float minI = (float)(I_min);
    float maxI = (float)(I_max);
	float in = (float) input;
	float set = (float) setpoint;

	error = set - in;    
	P = error*Kp;
	Integral = (float)(Integral+error);//*dt;

	if(Integral>=maxI)
	{
		Integral = maxI;
	}
	else if(Integral<=(-minI))
	{
        Integral =-minI;
	}
    
	I = Ki*Integral;
	Derevative = (error-PreError);//dt;
	D = Kd*Derevative;

	out = P+I+D;

	if(out>max)
	{
		//Integral+=max-out;
		out = max;
	}
	else if(out<min)
	{
		//Integral+=min-out;
		out=min;
	}
	PreError = error;
	return out;
}

uint8_t TIM5_CallBack()//Функция обработки срабатывания таймера на 5мс
{
    ArrayADC_RUD[CounterFilterRUD]=ReadADC1_channel0();
    CounterFilterRUD+=1;
    if(CounterFilterRUD>QuntityFilterRUD-1)
    {
        uint32_t arraySum=0;
        CounterFilterRUD=0;
        uint16_t i=0;
        while(i<QuntityFilterRUD)
        {
           arraySum+=ArrayADC_RUD[i]; 
           i++;
        }
        uint16_t Sum_sr = arraySum/QuntityFilterRUD;
        usRegAnalog[0]=Sum_sr;
        uint16_t deltaRUD_min;
        
        if(usRegAnalog[1]>usRegAnalog[2])
        {
            //Для нормального позиционирования руд
            if(usRegAnalog[2]>Sum_sr)
            {
                //если 0 значение руд ниже текущего значения потенциометра, то руд 0
                deltaRUD_min=0;
            }
            else
            {
                //если текущее значние потенциометра выше значения 0, то руд считаем
                deltaRUD_min = Sum_sr-usRegAnalog[2];
            }
            //учитываем изменение диапазона при уставках 0 и 100
            RUD=deltaRUD_min*100/(usRegAnalog[1]-usRegAnalog[2]);//смещение РУД
        }
        else
        {
            //Для инвертированого канала
            if(usRegAnalog[1]>Sum_sr)
            {
                //если 0 значение руд ниже текущего значения потенциометра, то руд 0
                deltaRUD_min=0;
            }
            else
            {
                //если текущее значние потенциометра выше значения 0, то руд считаем
                deltaRUD_min = Sum_sr-usRegAnalog[1];
            }
            //учитываем изменение диапазона при уставках 0 и 100
            RUD=100-deltaRUD_min*100/(usRegAnalog[2]-usRegAnalog[1]);//смещение РУД
        }

        if(RUD<=0 && RUD>200)
        {
            RUD=0;
        }
        else if(RUD>100 && RUD<200)
        {
            RUD=100;
        }
        
    }
    
    return 0;
}
uint8_t TIM4_CallBack()//Функция обработки срабатывания таймера на 50мс
{
    TxData[1]=(uint8_t) (RUD*2.5f);//формируем значение РУД с шифром J1939 для отправки в CAN
    HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &u_TxMailbox);//Передаем сообщение в CAN
    return 0;
}
/** System Clock Configuration
*/
void SystemClock_Config(void)
{

  RCC_OscInitTypeDef RCC_OscInitStruct;
  RCC_ClkInitTypeDef RCC_ClkInitStruct;

    /**Configure the main internal regulator output voltage 
    */
  __HAL_RCC_PWR_CLK_ENABLE();

  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /**Initializes the CPU, AHB and APB busses clocks 
    */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

    /**Activate the Over-Drive mode 
    */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

    /**Initializes the CPU, AHB and APB busses clocks 
    */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

    /**Configure the Systick interrupt time 
    */
  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq()/1000);

    /**Configure the Systick 
    */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
}

/* CAN1 init function */
static void MX_CAN1_Init(void)
{

  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 20;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_7TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = ENABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }
  
  sFilterConfig_0.FilterBank = 0;
  sFilterConfig_0.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig_0.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig_0.FilterIdHigh = (uint16_t)(0x18FEEF00>>13);
  sFilterConfig_0.FilterIdLow = (uint16_t)(0x18FEEF00<<3) | 0x04;
  sFilterConfig_0.FilterMaskIdHigh = (uint16_t)(0x1FFFFFFF>>13);
  sFilterConfig_0.FilterMaskIdLow = (uint16_t)(0x1FFFFFFF<<3) | 0x04;
  sFilterConfig_0.FilterFIFOAssignment = CAN_RX_FIFO1;
  sFilterConfig_0.FilterActivation = ENABLE;

  if(HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig_0) != HAL_OK)
  {
    Error_Handler();
  }

  sFilterConfig_1.FilterBank = 1;
  sFilterConfig_1.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig_1.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig_1.FilterIdHigh = (uint16_t)(0xCF00300>>13);
  sFilterConfig_1.FilterIdLow = (uint16_t)(0xCF00300<<3) | 0x04;
  sFilterConfig_1.FilterMaskIdHigh = (uint16_t)(0x0FFFF0FF>>13);
  sFilterConfig_1.FilterMaskIdLow = (uint16_t)(0x0FFFF0FF<<3) | 0x04;
  sFilterConfig_1.FilterFIFOAssignment = CAN_RX_FIFO1;
  sFilterConfig_1.FilterActivation = ENABLE;
  if(HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig_1) != HAL_OK)
  {
    Error_Handler();
  }

}

/* TIM9 init function */
static void MX_TIM9_Init(void)
{

  TIM_ClockConfigTypeDef sClockSourceConfig;

  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 180-1;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 50;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  if (HAL_TIM_Base_Init(&htim9) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim9, &sClockSourceConfig) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

}


static void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  
  //Настройка входов и выходов логических на портах С
  GPIOC->MODER = 0;
  GPIOC->MODER = 0b0100010000000000;
  GPIOC->PUPDR = 0;
  GPIOC->PUPDR = 0b0101010101010101010101; //ПОДТЯЖКА PC0-PC10 PULL-UP
  
  /*SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI0;
  SYSCFG->EXTICR[0] |= SYSCFG_EXTICR1_EXTI0_PC;
  EXTI->RTSR |= EXTI_RTSR_TR0;  // Включаем Rising
  EXTI->FTSR |= EXTI_FTSR_TR0;  // Включаем Falling
  EXTI->PR |= EXTI_PR_PR0;
  EXTI->IMR |= EXTI_IMR_MR0;
  NVIC_EnableIRQ(EXTI0_IRQn);*/
  
  
  GPIOA->MODER |= 0b11<<GPIO_MODER_MODE0_Pos;
  
  //Настройка PB0 для modbus
  GPIOB->MODER |= 0b01<<GPIO_MODER_MODE0_Pos;
  GPIOB->PUPDR |= 0b10<<GPIO_PUPDR_PUPD0_Pos;
  
}
static void MX_USART1_UART_Init(void)
{

  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    _Error_Handler(__FILE__, __LINE__);
  }

}

uint16_t SetPWM_agr(Agregate_Name name, uint16_t setPWM)
{
    if(ReadPin_C(name)==Agr_On)
    {        
        usRegAnalog[name+11]=setPWM;
        return setPWM;
    }
    else
    {
        usRegAnalog[name+11]=800;
        return 800; 
    }
}
void ADC1_Init()
{
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;//ТАКТИРОВАНИЕ ADC1
    ADC1->CR2 &= ~ADC_CR2_ADON; // запретить АЦП

    ADC1->CR1 = 0;      // запрещаем все в управляющих регистрах
    ADC1->CR2 = 0;

    ADC1->CR2 &= ~ADC_CR2_CONT; // запрет непрерывного режима
    ADC1->CR1 &= ~ADC_CR1_SCAN; // запрет режима сканирования

    ADC1->SMPR2 |= 0b111<<ADC_SMPR2_SMP0_Pos; //Задаем длительность выборки для 0 канала АЦП1 

    ADC1->SQR1 |= 0b0000<<ADC_SQR1_L_Pos; //устанавливаем, что будет опрашиваться один регулярный канал
    ADC1->SQR3 |= 0b0000<<ADC_SQR3_SQ1_Pos; //опрашивается 0 канал
    
    ADC1->CR2 |= ADC_CR2_ADON; // разрешить АЦП
}
uint16_t ReadADC1_channel0()
{
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while(!(ADC1->SR & ADC_SR_EOC)); // ожидание завершения преобразования
    return ADC1->DR;
}
void TIM2_Init(void)
{
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM2EN);  //Запуск тактирования таймера 2
    TIM2->CR1 = 0;
    //SET_BIT(TIM2->CR1, TIM_CR1_ARPE); //Auto-reload preload enable
    TIM2->PSC = 90 - 1;
    TIM2->ARR = 20000;
    SET_BIT(TIM2->DIER, TIM_DIER_UIE); //Update interrupt enable
    NVIC_EnableIRQ(TIM2_IRQn); //Разрешить прерывания по таймеру 2
    TIM2->SR &= ~TIM_SR_UIF;
    SET_BIT(TIM2->CR1, TIM_CR1_CEN);  //Запуск таймера
    
    GPIOA->MODER |= (0b10U << GPIO_MODER_MODE15_Pos);
    GPIOA->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR15;
    GPIOA->AFR[1] &= ~(0b0001 << GPIO_AFRH_AFSEL15_Pos);
    GPIOA->AFR[1] |= (0b0001 << GPIO_AFRH_AFSEL15_Pos);
    
    MODIFY_REG(TIM2->CCMR1, TIM_CCMR1_CC1S_Msk, 0b00 << TIM_CCMR1_CC1S_Pos);  //CC1 channel is configured as output
    CLEAR_BIT(TIM2->CCMR1, TIM_CCMR1_OC1FE); //Fast mode disable
    SET_BIT(TIM2->CCMR1, TIM_CCMR1_OC1PE);  //Preload enable
    MODIFY_REG(TIM2->CCMR1, TIM_CCMR1_OC1M_Msk, 0b110 << TIM_CCMR1_OC1M_Pos); //PWM MODE 1
    CLEAR_BIT(TIM2->CCMR1, TIM_CCMR1_OC1CE); //OC1Ref is not affected by the ETRF input
    SET_BIT(TIM2->CCER, TIM_CCER_CC1P);  // Активный уровень HIGH (полярность не инвертирована)
    SET_BIT(TIM2->CCER, TIM_CCER_CC1E);    // Включить вывод сигнала на канале 1 (PA15)
    
    GPIOB->MODER |= (0b10U << GPIO_MODER_MODE3_Pos);
    GPIOB->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR3;
    GPIOB->AFR[0] &= ~(0b0001 << GPIO_AFRL_AFSEL3_Pos);
    GPIOB->AFR[0] |= (0b0001 << GPIO_AFRL_AFSEL3_Pos);
    
    MODIFY_REG(TIM2->CCMR1, TIM_CCMR1_CC2S_Msk, 0b00 << TIM_CCMR1_CC2S_Pos); //CC1 channel is configured as output
    CLEAR_BIT(TIM2->CCMR1, TIM_CCMR1_OC2FE); //Fast mode disable
    SET_BIT(TIM2->CCMR1, TIM_CCMR1_OC2PE); //Preload enable
    MODIFY_REG(TIM2->CCMR1, TIM_CCMR1_OC2M_Msk, 0b110 << TIM_CCMR1_OC2M_Pos); //PWM MODE 1
    CLEAR_BIT(TIM2->CCMR1, TIM_CCMR1_OC2CE); //OC1Ref is not affected by the ETRF input
    SET_BIT(TIM2->CCER, TIM_CCER_CC2P);  // Активный уровень HIGH (полярность не инвертирована)
    SET_BIT(TIM2->CCER, TIM_CCER_CC2E);    // Включить вывод сигнала на канале 1 (PB3)
    
    GPIOB->MODER |= (0b10U << GPIO_MODER_MODE2_Pos);
    GPIOB->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR2;
    GPIOB->AFR[0] &= ~(0b0001 << GPIO_AFRL_AFSEL2_Pos);
    GPIOB->AFR[0] |= (0b0001 << GPIO_AFRL_AFSEL2_Pos);
    
    MODIFY_REG(TIM2->CCMR2, TIM_CCMR2_CC3S_Msk, 0b00 << TIM_CCMR2_CC3S_Pos); //CC1 channel is configured as output
    CLEAR_BIT(TIM2->CCMR2, TIM_CCMR2_OC3FE); //Fast mode disable
    SET_BIT(TIM2->CCMR2, TIM_CCMR2_OC3PE); //Preload enable
    MODIFY_REG(TIM2->CCMR2, TIM_CCMR2_OC3M_Msk, 0b110 << TIM_CCMR2_OC3M_Pos); //PWM MODE 1
    CLEAR_BIT(TIM2->CCMR2, TIM_CCMR2_OC3CE); //OC1Ref is not affected by the ETRF input
    SET_BIT(TIM2->CCER, TIM_CCER_CC3P);  // Активный уровень HIGH (полярность не инвертирована)
    SET_BIT(TIM2->CCER, TIM_CCER_CC3E);    // Включить вывод сигнала на канале 1 (PB3)
    
    GPIOB->MODER |= (0b10U << GPIO_MODER_MODE10_Pos);
    GPIOB->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR10;
    GPIOB->AFR[1] &= ~(0b0001 << GPIO_AFRH_AFSEL10_Pos);
    GPIOB->AFR[1] |= (0b0001 << GPIO_AFRH_AFSEL10_Pos);
    
    MODIFY_REG(TIM2->CCMR2, TIM_CCMR2_CC4S_Msk, 0b00 << TIM_CCMR2_CC4S_Pos); //CC1 channel is configured as output
    CLEAR_BIT(TIM2->CCMR2, TIM_CCMR2_OC4FE); //Fast mode disable
    SET_BIT(TIM2->CCMR2, TIM_CCMR2_OC4PE); //Preload enable
    MODIFY_REG(TIM2->CCMR2, TIM_CCMR2_OC4M_Msk, 0b110 << TIM_CCMR1_OC2M_Pos); //PWM MODE 1
    CLEAR_BIT(TIM2->CCMR2, TIM_CCMR2_OC4CE); //OC1Ref is not affected by the ETRF input
    SET_BIT(TIM2->CCER, TIM_CCER_CC4P);  // Активный уровень HIGH (полярность не инвертирована)
    SET_BIT(TIM2->CCER, TIM_CCER_CC4E);    // Включить вывод сигнала на канале 1 (PB3)
    
    /*TIM2->CCR1 = 1000;
    TIM2->CCR2 = 1000;
    TIM2->CCR3 = 1000;
    TIM2->CCR4 = 1000;*/
}
void TIM3_Init(void)
{
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM3EN);  //Запуск тактирования таймера 2
    TIM3->CR1 = 0;
    //SET_BIT(TIM2->CR1, TIM_CR1_ARPE); //Auto-reload preload enable
    TIM3->PSC = 90 - 1;
    TIM3->ARR = 20000;
    SET_BIT(TIM3->DIER, TIM_DIER_UIE); //Update interrupt enable
    NVIC_EnableIRQ(TIM3_IRQn); //Разрешить прерывания по таймеру 2
    TIM3->SR &= ~TIM_SR_UIF;
    SET_BIT(TIM3->CR1, TIM_CR1_CEN);  //Запуск таймера
    
    GPIOC->MODER |= (0b10U << GPIO_MODER_MODE6_Pos);
    GPIOC->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR6;
    GPIOC->AFR[0] &= ~(0b0010 << GPIO_AFRL_AFSEL6_Pos);
    GPIOC->AFR[0] |= (0b0010 << GPIO_AFRL_AFSEL6_Pos);
    
    MODIFY_REG(TIM3->CCMR1, TIM_CCMR1_CC1S_Msk, 0b00 << TIM_CCMR1_CC1S_Pos);  //CC1 channel is configured as output
    CLEAR_BIT(TIM3->CCMR1, TIM_CCMR1_OC1FE); //Fast mode disable
    SET_BIT(TIM3->CCMR1, TIM_CCMR1_OC1PE);  //Preload enable
    MODIFY_REG(TIM3->CCMR1, TIM_CCMR1_OC1M_Msk, 0b110 << TIM_CCMR1_OC1M_Pos); //PWM MODE 1
    CLEAR_BIT(TIM3->CCMR1, TIM_CCMR1_OC1CE); //OC1Ref is not affected by the ETRF input
    SET_BIT(TIM3->CCER, TIM_CCER_CC1P);  // Активный уровень HIGH (полярность не инвертирована)
    SET_BIT(TIM3->CCER, TIM_CCER_CC1E);    // Включить вывод сигнала на канале 1 (PC6)
    /*TIM3->CCR1 = 1000;*/
}
void TIM4_Init(void)
{
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM4EN);  //Запуск тактирования таймера 2
    TIM4->CR1 = 0;
    //SET_BIT(TIM2->CR1, TIM_CR1_ARPE); //Auto-reload preload enable
    TIM4->PSC = 900 - 1;
    TIM4->ARR = 5000 - 1;
    SET_BIT(TIM4->DIER, TIM_DIER_UIE); //Update interrupt enable
    NVIC_EnableIRQ(TIM4_IRQn); //Разрешить прерывания по таймеру 2
    TIM4->SR &= ~TIM_SR_UIF;
    SET_BIT(TIM4->CR1, TIM_CR1_CEN);  //Запуск таймера
}
void TIM5_Init(void)
{
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM5EN);  //Запуск тактирования таймера 2
    TIM5->CR1 = 0;
    //SET_BIT(TIM2->CR1, TIM_CR1_ARPE); //Auto-reload preload enable
    TIM5->PSC = 900 - 1;
    TIM5->ARR = 5000 - 1;
    SET_BIT(TIM5->DIER, TIM_DIER_UIE); //Update interrupt enable
    NVIC_EnableIRQ(TIM5_IRQn); //Разрешить прерывания по таймеру 2
    TIM5->SR &= ~TIM_SR_UIF;
    SET_BIT(TIM5->CR1, TIM_CR1_CEN);  //Запуск таймера
}
void TIM7_Init(void)
{
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM7EN);  //Запуск тактирования таймера 7
    TIM7->CR1 = 0;
    //SET_BIT(TIM2->CR1, TIM_CR1_ARPE); //Auto-reload preload enable
    TIM7->PSC = 900 - 1;
    TIM7->ARR = 10000 - 1;
    SET_BIT(TIM7->DIER, TIM_DIER_UIE); //Update interrupt enable
    NVIC_EnableIRQ(TIM7_IRQn); //Разрешить прерывания по таймеру 2
    TIM7->SR &= ~TIM_SR_UIF;
    SET_BIT(TIM7->CR1, TIM_CR1_CEN);  //Запуск таймера
}
void TIM17_Start(uint16_t interval_ms)
{
    TIM7->ARR = interval_ms;
    SET_BIT(TIM7->CR1, TIM_CR1_CEN);  //Запуск таймера
}
uint8_t ReadPin_C(uint8_t bit)
{    
    return READ_BIT(GPIOC->IDR, 0x1UL << bit)>>bit;
}
void SetPin_C(uint8_t bit, uint8_t status)
{
    if(status)
    {
        GPIOC->BSRR |= 0x1UL << bit; 
    }
    else 
    {
        GPIOC->BSRR |= 0x1UL << (bit+16U);
    }
    
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &RxHeader, RxData) == HAL_OK)//Читаем в массив RxData
    {
        if(RxHeader.ExtId == 0xcf00300)
    	{
    		RUD_fact = RxData[1];
    	}
        if(RxHeader.ExtId == 0x18feef00)
        {
            PressureOil_fact = RxData[3]*4;
            usRegAnalog[16] = PressureOil_fact;
            usRegAnalog[4]=(uint16_t)PID(PressureOil_fact, usRegAnalog[3], usRegAnalog[5],  usRegAnalog[7], usRegAnalog[6],
                usRegAnalog[8], usRegAnalog[9], usRegAnalog[11], usRegAnalog[10], 0.5);//вычисление сигнала на маслонасос через пид
            if((FLAG_Successful_Launch==1 || ReadPin_C(0)==Prem_ON) && usRegAnalog[19]==1)
            {
                //если вкл зажигание
              PWM_NP(SetPWM_agr(AGR_NP, usRegAnalog[4]) );//устанавливаем значение маслонасоса  
            }
            else
            {
                
            }
            
        }
    }
}
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan) //прерывание ошибок
{
    uint32_t err = HAL_CAN_GetError(hcan);
}
eMBErrorCode eMBRegInputCB(UCHAR * pucRegBuffer, USHORT usAddress, USHORT usNRegs)
{
    eMBErrorCode eStatus = MB_ENOERR;
    return eStatus;
}

/*----------------------------------------------------------------------------*/
eMBErrorCode eMBRegHoldingCB(UCHAR * pucRegBuffer, USHORT usAddress, USHORT usNRegs,
                             eMBRegisterMode eMode)
{
  eMBErrorCode eStatus = MB_ENOERR;
  int iRegIndex;
  if ((usAddress >= REG_ADRESS_INPUT_START) &&
      (usAddress + usNRegs <= REG_ADRESS_INPUT_START + REG_INPUT_NUMBER_REGS))
  {
    if(eMode == MB_REG_READ)
    {
        iRegIndex = (int)(usAddress - usRegAdressInputStart);

        while(usNRegs > 0)
        {
            *pucRegBuffer++ = (unsigned char)(usRegAnalog[iRegIndex] >> 8);
            *pucRegBuffer++ = (unsigned char)(usRegAnalog[iRegIndex] & 0xFF);

            iRegIndex++;
            usNRegs--;
        }
    }
    else if(eMode == MB_REG_WRITE)
    {
      usRegAnalog[usAddress-1]= pucRegBuffer[0]<<8 | pucRegBuffer[1];
      if(usAddress==30)
      {
          if(usRegAnalog[29]==1)
          {
            Flash_Write(SectorFlash_7, FLASH_SECTOR_7, usRegAnalog, REG_INPUT_NUMBER_REGS);
            usRegAnalog[29]=0;
          }
          
      }
      
    }
    else
    {
        eStatus = MB_ENOREG;
    }

  }
  else
  {
    eStatus = MB_ENOREG;
  }
  return eStatus;
}
/*----------------------------------------------------------------------------*/
eMBErrorCode eMBRegCoilsCB(UCHAR * pucRegBuffer, USHORT usAddress, USHORT usNCoils,
                           eMBRegisterMode eMode)
{
  eMBErrorCode eStatus = MB_ENOERR;
  eStatus = MB_ENOREG;
  return eStatus;
}
/*----------------------------------------------------------------------------*/
eMBErrorCode eMBRegDiscreteCB(UCHAR * pucRegBuffer, USHORT usAddress, USHORT usNDiscrete)
{
  eMBErrorCode eStatus = MB_ENOERR;
  eStatus = MB_ENOREG;
  return eStatus;
}
/**
  * @brief  This function is executed in case of error occurrence.
  * @param  None
  * @retval None
  */
void _Error_Handler(char * file, int line)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  while(1) 
  {
  }
  /* USER CODE END Error_Handler_Debug */ 
}

#ifdef USE_FULL_ASSERT

/**
   * @brief Reports the name of the source file and the source line number
   * where the assert_param error has occurred.
   * @param file: pointer to the source file name
   * @param line: assert_param error line source number
   * @retval None
   */
void assert_failed(uint8_t* file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
    ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */

}

#endif

/**
  * @}
  */ 

/**
  * @}
*/ 

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
