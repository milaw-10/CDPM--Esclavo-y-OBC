/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Lora.h"
#include <string.h>
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// ===== Comunicacion con la OBC (USART2) =====
uint8_t rx_byte;                  // byte recibido por interrupcion
char rx_line[64];                 // linea armada por la ISR
volatile uint8_t rx_idx = 0;
volatile uint8_t line_ready = 0;  // 1 = hay una linea completa
char cmd_local[64];               // copia local de la linea para procesarla sin que la ISR la pise
char tx_buf[100];

// ===== Rele de las etapas de TX =====
// El pin se configura en CubeMX como GPIO_Output con User Label "RELE"
#define RELE_ACTIVO_BAJO  0       // 1 si el modulo de rele se activa con nivel bajo
volatile uint8_t rele_estado = 0; // 1 = TX activa, 0 = TX cortada

// ===== LoRa =====
LoRa myLoRa;
uint8_t Lora_stat = 0;
char buf_tx[100];
char buf_rx[128];
uint8_t send_data[9] = {0x00, 0x01, 0x05, 0x02, 0x05, 0x06, 0x07, 0x08, 0x09};
uint8_t received_data[16];  // Buffer mas grande para recibir comandos del maestro
uint8_t packet_size;
volatile uint8_t data_received_flag = 0;  // Flag para indicar que se recibieron datos
uint32_t last_receive_time = 0;  // Timestamp de la ultima recepcion

// Variables para validacion de datos
uint8_t last_valid_packet[16];
uint32_t last_valid_time = 0;

// Configuracion del esclavo
const uint8_t ESCLAVO_ID = 0x01;  // ID de este esclavo
const uint8_t MAESTRO_ID = 0x00;  // ID del maestro

// Variables para la trama:
uint8_t voltaje = 4;
uint8_t corriente = 2;
uint8_t potencia = 60;
uint8_t temperatura = 30;

// ===== Housekeeping (HK) =====
// Se toma 1 paquete por minuto y se guarda en un buffer circular en RAM.
// La OBC los va pidiendo (comando HK) cuando la TX esta activa y confirma cada uno (HKACK).
#define HK_PERIODO_MS   5000UL   // 1 paquete por minuto (req. 1.4). Para probar: 5000UL
#define HK_BUF_SIZE     128       // 128 paquetes = ~2 h de autonomia a 1 paquete/min

typedef struct {
  uint16_t seq;     // numero de secuencia
  uint32_t t_s;     // segundos desde el arranque del STM32
  uint16_t v, i, p, t;
  uint8_t  rele;    // estado del rele (TX) cuando se tomo el paquete
} hk_packet_t;

hk_packet_t hk_buf[HK_BUF_SIZE];
uint16_t hk_head = 0;        // proximo lugar donde escribir
uint16_t hk_tail = 0;        // paquete mas viejo
uint16_t hk_count = 0;       // paquetes almacenados
uint16_t hk_seq = 0;         // contador de secuencia
uint32_t hk_overflow = 0;    // paquetes pisados por buffer lleno
uint32_t hk_ultimo_ms = 0;

// Declaracion de funciones
uint8_t is_valid_packet(uint8_t* data, uint8_t length);
void procesar_comando_esclavo(uint8_t* buffer, uint8_t length);

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void set_rele(uint8_t on);
void hk_tarea(void);
void hk_enviar_mas_antiguo(void);
void hk_confirmar(uint16_t seq);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Para comunicar el ESCLAVO con la OBC */
/* CALLBACK PARA CUANDO LLEGUE UN BYTE DE LA OBC AL ESCLAVO (USART2) */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    if (rx_byte == '\n')
    {
      if (rx_idx > 0)
      {
        rx_line[rx_idx] = '\0';
        line_ready = 1;
      }
      rx_idx = 0;
    }
    else if (rx_byte != '\r' && rx_idx < sizeof(rx_line) - 1)
    {
      rx_line[rx_idx++] = rx_byte;
    }

    // Volver a habilitar la recepcion del proximo byte
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  set_rele(0);                                 // el rele arranca SIEMPRE apagado
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);   // arrancar recepcion desde la OBC

  myLoRa = newLoRa();

  myLoRa.CS_port         = NSS_GPIO_Port;
  myLoRa.CS_pin          = NSS_Pin;
  myLoRa.reset_port      = RST_GPIO_Port;
  myLoRa.reset_pin       = RST_Pin;
  myLoRa.DIO0_port       = DIO0_GPIO_Port;
  myLoRa.DIO0_pin        = DIO0_Pin;
  myLoRa.hSPIx           = &hspi1;

  myLoRa.frequency             = 434;             // default = 433 MHz
  myLoRa.spredingFactor        = SF_7;            // Cambiar a SF_8 para mejor inmunidad a ruido
  myLoRa.bandWidth             = BW_125KHz;       // default = BW_125KHz
  myLoRa.crcRate               = CR_4_5;          // Cambiar a CR_4_8 para mejor correccion de errores
  myLoRa.power                 = POWER_17db;      // Reducir potencia para evitar interferencias
  myLoRa.overCurrentProtection = 100;             // default = 100 mA
  myLoRa.preamble              = 12;              // Aumentar preambulo para mejor sincronizacion

  LoRa_reset(&myLoRa);

  if(LoRa_init(&myLoRa) == LORA_OK)
  {
    sprintf(buf_tx, "LoRa initialized successfully\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);
    Lora_stat = 1;
  }
  else
  {
    sprintf(buf_tx, "LoRa initialization failed\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);
    Lora_stat = 0;
  }

  // START CONTINUOUS RECEIVING -----------------------------------
  LoRa_startReceiving(&myLoRa);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* ---------- Recepcion LoRa ---------- */
    if(data_received_flag)
    {
      data_received_flag = 0;  // Limpiar flag

      sprintf(buf_tx, "DIO0 interrupt - Data received\r\n");
      HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);

      // Intentar recibir los datos
      packet_size = LoRa_receive(&myLoRa, received_data, sizeof(received_data));

      if(packet_size > 0)
      {
        // Mostrar datos recibidos
        sprintf(buf_tx, "Received data (%d bytes): ", packet_size);
        for(int i=0; i<packet_size; i++)
        {
          sprintf(buf_tx + strlen(buf_tx), "%02d ", received_data[i]);
        }
        sprintf(buf_tx + strlen(buf_tx), "\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);

        // Validar el paquete
        if(received_data[0] == 1) {
          // Enviar trama de datos:
          uint8_t respuesta[10];
          respuesta[0] = voltaje;
          respuesta[1] = corriente;
          respuesta[2] = potencia;
          respuesta[3] = temperatura;

          sprintf(buf_tx, "Enviando respuesta al maestro...\r\n");
          HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);

          LoRa_transmit(&myLoRa, respuesta, 4, 2000);
          LoRa_startReceiving(&myLoRa);

          sprintf(buf_tx, "Respuesta enviada correctamente \r\n");
          HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);
        }
      }
      else
      {
        sprintf(buf_tx, "Interrupcion pero sin datos validos\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);
      }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ---------- Peticiones de la OBC por USART2 ---------- */
    if (line_ready)
    {
      // Copia local para que la ISR no pise la linea mientras se procesa
      __disable_irq();
      strncpy(cmd_local, rx_line, sizeof(cmd_local) - 1);
      cmd_local[sizeof(cmd_local) - 1] = '\0';
      line_ready = 0;
      __enable_irq();

      int val;
      unsigned int seq;

      if (strcmp(cmd_local, "MED") == 0)
      {
        // La OBC pide las mediciones: se envian V, I, P, T
        int n = snprintf(tx_buf, sizeof(tx_buf),
                         "V:%u,I:%u,P:%u,T:%u\r\n",
                         voltaje, corriente, potencia, temperatura);
        HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf, n, 100);
      }
      else if (sscanf(cmd_local, "RELE,%d", &val) == 1)
      {
        // La OBC ordena encender (1) o apagar (0) las etapas de TX
        set_rele(val != 0);
      }
      else if (strcmp(cmd_local, "HK") == 0)
      {
        // La OBC pide el paquete de housekeeping mas viejo
        hk_enviar_mas_antiguo();
      }
      else if (sscanf(cmd_local, "HKACK,%u", &seq) == 1)
      {
        // La OBC confirma que recibio bien ese paquete: se libera del buffer
        hk_confirmar((uint16_t)seq);
      }

      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);   // parpadea el LED
    }

    /* ---------- Housekeeping: toma de muestras periodica ---------- */
    hk_tarea();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* Activa o desactiva el rele de las etapas de TX */
void set_rele(uint8_t on)
{
  rele_estado = on ? 1 : 0;
  uint8_t nivel = RELE_ACTIVO_BAJO ? !on : on;
  HAL_GPIO_WritePin(RELE_GPIO_Port, RELE_Pin, nivel ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ===================== HOUSEKEEPING ===================== */

/* Checksum XOR de un string (estilo NMEA) */
static uint8_t hk_xor(const char *s)
{
  uint8_t x = 0;
  while (*s) x ^= (uint8_t)*s++;
  return x;
}

/* Toma una muestra y la guarda en el buffer circular (siempre, haya TX o no) */
static void hk_guardar(void)
{
  hk_packet_t *pk = &hk_buf[hk_head];
  pk->seq  = hk_seq++;
  pk->t_s  = HAL_GetTick() / 1000UL;
  pk->v    = voltaje;
  pk->i    = corriente;
  pk->p    = potencia;
  pk->t    = temperatura;
  pk->rele = rele_estado;

  hk_head = (hk_head + 1) % HK_BUF_SIZE;
  if (hk_count == HK_BUF_SIZE)
  {
    hk_tail = (hk_tail + 1) % HK_BUF_SIZE;   // buffer lleno: se pisa el mas viejo
    hk_overflow++;
  }
  else
  {
    hk_count++;
  }
}

/* Llamar en el lazo principal: guarda 1 paquete cada HK_PERIODO_MS */
void hk_tarea(void)
{
  if (HAL_GetTick() - hk_ultimo_ms >= HK_PERIODO_MS)
  {
    hk_ultimo_ms = HAL_GetTick();
    hk_guardar();
  }
}

/* Responde al comando HK con el paquete mas viejo SIN borrarlo.
   Formato: $HK,<pendientes>,<seq>,<t_s>,<v>,<i>,<p>,<t>,<rele>*<XOR hex>
   Si no hay nada guardado responde NOHK. */
void hk_enviar_mas_antiguo(void)
{
  if (hk_count == 0)
  {
    HAL_UART_Transmit(&huart2, (uint8_t *)"NOHK\r\n", 6, 100);
    return;
  }

  hk_packet_t *pk = &hk_buf[hk_tail];
  char payload[64];
  snprintf(payload, sizeof(payload), "HK,%u,%u,%lu,%u,%u,%u,%u,%u",
           hk_count, pk->seq, (unsigned long)pk->t_s,
           pk->v, pk->i, pk->p, pk->t, pk->rele);

  int n = snprintf(tx_buf, sizeof(tx_buf), "$%s*%02X\r\n", payload, hk_xor(payload));
  HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf, n, 100);
}

/* Comando HKACK,<seq>: borra el paquete mas viejo solo si coincide la secuencia */
void hk_confirmar(uint16_t seq)
{
  if (hk_count > 0 && hk_buf[hk_tail].seq == seq)
  {
    hk_tail = (hk_tail + 1) % HK_BUF_SIZE;
    hk_count--;
  }
}

/* Interrupcion del DIO0 del LoRa: solo marca el flag (sin bloquear en la ISR) */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == DIO0_Pin)
  {
    data_received_flag = 1;
    last_receive_time = HAL_GetTick();
  }
}

// Funcion para validar si un paquete es valido
uint8_t is_valid_packet(uint8_t* data, uint8_t length)
{
  // Validaciones basicas
  if(length < 3) return 0;  // Minimo 3 bytes

  // Formato del maestro: ID_ESCLAVO, ID_MAESTRO, COMANDO
  // Verificar si es un comando del maestro dirigido a este esclavo
  if(data[0] == 0x01)  // ID de este esclavo (0x01)
  {
    if(data[1] == 0x00)  // ID del maestro (0x00)
    {
      // Validar comando (deberia ser un comando conocido)
      if(data[2] >= 0x01 && data[2] <= 0x0F)  // Comandos validos
      {
        return 1;  // Paquete valido del maestro
      }
    }
  }

  // Verificar si es una respuesta de otro esclavo al maestro
  if(data[0] >= 0x02 && data[0] <= 0x0F)  // ID de otro esclavo
  {
    if(data[1] == 0x00)  // Dirigido al maestro
    {
      return 1;  // Posible respuesta valida de otro esclavo
    }
  }

  return 0;  // Paquete no valido
}

void procesar_comando_esclavo(uint8_t* buffer, uint8_t length)
{
  // Enviar respuesta
  uint8_t respuesta[10];
  respuesta[0] = MAESTRO_ID;        // Para el maestro
  respuesta[1] = ESCLAVO_ID;        // De este esclavo
  respuesta[2] = 0x05;              // CMD_RESPUESTA_DATOS
  sprintf(buf_tx, "Enviando respuesta al maestro...\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);

  LoRa_transmit(&myLoRa, respuesta, 10, 2000);
  LoRa_startReceiving(&myLoRa);

  sprintf(buf_tx, "Respuesta enviada correctamente \r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)buf_tx, strlen(buf_tx), HAL_MAX_DELAY);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */