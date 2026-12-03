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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_core.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  BL_IDLE,        /* Waiting for an upload or a button press */
  BL_RECEIVING    /* An upload (size header + image) is in progress */
} BootloaderState;

typedef enum
{
  UPLOAD_OK = 0,
  UPLOAD_ERR_BAD_SIZE,     /* Size header is 0 or larger than the app region */
  UPLOAD_ERR_TIMEOUT,      /* Host stopped sending before the full image arrived */
  UPLOAD_ERR_ERASE,        /* HAL_FLASHEx_Erase() failed */
  UPLOAD_ERR_PROGRAM       /* HAL_FLASH_Program() failed or read-back mismatch */
} UploadResult;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_ADDRESS     0x08010000UL   /* Start of the application image */
#define APP_END         0x08100000UL   /* End of 1 MB flash (exclusive) */
#define APP_MAX_SIZE    (APP_END - APP_ADDRESS)   /* 960 KB */
#define SRAM_START      0x20000000UL
#define SRAM_END        0x20040000UL   /* 256 KB SRAM1 (matches linker _estack) */

#define SIZE_HEADER_LEN 4U             /* Image size, uint32 little-endian */

/* If the host goes quiet for this long mid-upload, the transfer has failed. */
#define RX_IDLE_TIMEOUT_MS  1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef hlpuart1;

/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS;   /* Defined in usb_device.c */

static BootloaderState blState      = BL_IDLE;
static uint32_t        lastRxTick    = 0;
static char            statusMsg[64];      /* Must outlive the USB transmit */

/* Upload state (Requirement 1) */
static uint8_t      sizeHeader[SIZE_HEADER_LEN];
static uint32_t     headerCount;     /* Header bytes received so far */
static uint32_t     imageSize;       /* Decoded from the header */
static uint32_t     bytesReceived;   /* Image bytes received so far */
static UploadResult uploadResult;

/* Flash programming state (Requirement 2) */
static uint32_t flashWriteAddr;      /* Next double word to program */
static uint32_t flashErrorAddr;      /* Where an erase/program failed */
static uint8_t  flashUnlocked;
static uint8_t  dwBuffer[8];         /* Incoming bytes waiting to fill a double word */
static uint32_t dwCount;             /* How many bytes are in dwBuffer */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_LPUART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void JumpToApplication(void);
static void SendStatus(const char *msg);
static void WaitForTxComplete(void);
static UploadResult Flash_BeginUpload(uint32_t size);
static void Flash_AddByte(uint8_t b);
static void Flash_EndUpload(void);
static void Upload_Start(void);
static void Upload_HandleByte(uint8_t b);
static void Upload_Finish(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  Hand control to the application at APP_ADDRESS.
  *         The first word of the app's vector table is its initial stack
  *         pointer; the second word is the address of its Reset_Handler.
  *         Returns only if no valid application is present.
  */
static void JumpToApplication(void)
{
  uint32_t appStack = *(volatile uint32_t *)APP_ADDRESS;
  uint32_t appEntry = *(volatile uint32_t *)(APP_ADDRESS + 4U);

  /* Erased flash reads 0xFFFFFFFF - don't jump into nothing. */
  if (appStack < SRAM_START || appStack > SRAM_END)
  {
    return;
  }

  /* Shut down everything the bootloader started so the application begins
     from a state close to a real reset. */
  USBD_DeInit(&hUsbDeviceFS);
  HAL_RCC_DeInit();
  HAL_DeInit();

  __disable_irq();

  SysTick->CTRL = 0;
  SysTick->LOAD = 0;
  SysTick->VAL  = 0;

  /* Disable and clear every pending interrupt in the NVIC. */
  for (uint32_t i = 0; i < (sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0])); i++)
  {
    NVIC->ICER[i] = 0xFFFFFFFFU;
    NVIC->ICPR[i] = 0xFFFFFFFFU;
  }

  /* Point the CPU at the application's vector table and stack. */
  SCB->VTOR = APP_ADDRESS;
  __DSB();
  __ISB();
  __set_MSP(appStack);

  /* The application expects interrupts enabled, as after a reset. */
  __enable_irq();

  void (*appResetHandler)(void) = (void (*)(void))appEntry;
  appResetHandler();

  while (1) { }   /* Should never get here */
}

/**
  * @brief  Send a short text message back to the PC over the USB COM port.
  *         Retries briefly if a previous transmit is still in progress.
  */
static void SendStatus(const char *msg)
{
  uint32_t start = HAL_GetTick();
  int len = snprintf(statusMsg, sizeof(statusMsg), "%s", msg);

  while (CDC_Transmit_FS((uint8_t *)statusMsg, (uint16_t)len) == USBD_BUSY)
  {
    if (HAL_GetTick() - start > 100U)
    {
      break;   /* PC isn't reading the port - give up rather than hang */
    }
  }
}

/**
  * @brief  Wait (up to 100 ms) for the last USB transmit to finish, then give
  *         the host a moment to read it. CDC_Transmit_FS() only queues data,
  *         so jumping straight away would shut USB down mid-message.
  */
static void WaitForTxComplete(void)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  uint32_t start = HAL_GetTick();

  while (hcdc != NULL && hcdc->TxState != 0U && (HAL_GetTick() - start) < 100U)
  {
  }
  HAL_Delay(50);
}

/* ---------------------------------------------------------------------------
 * Requirement 2: flash programming
 *
 * The STM32L496 has 1 MB of flash split into two 512 KB banks of 2 KB pages.
 * Flash can only be programmed one aligned 64-bit double word at a time, and
 * only after the page containing it has been erased (all 0xFF).
 *
 * Because the host sends the image size first, we know exactly how many
 * pages the new image spans: ceil(size / 2 KB). Those pages - and only
 * those - are erased before anything is programmed. While the erase runs
 * (~22 ms per page) the host is held off by USB flow control (see
 * CDC_ReadByte), so no data is lost.
 * ------------------------------------------------------------------------- */

/** Erase the single 2 KB page that contains addr. */
static HAL_StatusTypeDef Flash_ErasePage(uint32_t addr)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t pageError = 0;
  uint32_t offset = addr - FLASH_BASE;

  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.NbPages   = 1;
  if (offset < FLASH_BANK_SIZE)
  {
    erase.Banks = FLASH_BANK_1;
    erase.Page  = offset / FLASH_PAGE_SIZE;
  }
  else
  {
    erase.Banks = FLASH_BANK_2;
    erase.Page  = (offset - FLASH_BANK_SIZE) / FLASH_PAGE_SIZE;
  }
  return HAL_FLASHEx_Erase(&erase, &pageError);
}

/** Program the 8 bytes in dwBuffer at flashWriteAddr (page already erased). */
static void Flash_WriteDoubleWord(void)
{
  if (uploadResult != UPLOAD_OK)
  {
    return;   /* Already failed - ignore the rest of the image */
  }

  /* Never program outside the application region. (Can't happen when the
     size header was validated, but flash writes deserve a second check.) */
  if (flashWriteAddr < APP_ADDRESS || flashWriteAddr >= APP_END)
  {
    flashErrorAddr = flashWriteAddr;
    uploadResult   = UPLOAD_ERR_PROGRAM;
    return;
  }

  uint64_t data;
  memcpy(&data, dwBuffer, sizeof(data));   /* Little-endian, same as the .bin */

  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, flashWriteAddr, data) != HAL_OK ||
      *(volatile uint64_t *)flashWriteAddr != data)
  {
    flashErrorAddr = flashWriteAddr;
    uploadResult   = UPLOAD_ERR_PROGRAM;
    return;
  }
  flashWriteAddr += 8U;
}

/**
  * @brief  Unlock flash and erase exactly the pages a `size`-byte image needs.
  *         Called once the size header has been received and validated.
  */
static UploadResult Flash_BeginUpload(uint32_t size)
{
  uint32_t numPages = (size + FLASH_PAGE_SIZE - 1U) / FLASH_PAGE_SIZE;   /* round up */

  flashWriteAddr = APP_ADDRESS;
  dwCount        = 0;

  HAL_FLASH_Unlock();
  flashUnlocked = 1;
  /* Clear stale error flags (e.g. PGSERR is often set after a debug
     session) - any set flag makes the next erase/program fail. */
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  /* Erase page by page: the region can straddle the bank 1 / bank 2
     boundary at 0x08080000, and one HAL erase call only covers one bank. */
  for (uint32_t i = 0; i < numPages; i++)
  {
    uint32_t pageAddr = APP_ADDRESS + i * FLASH_PAGE_SIZE;
    if (Flash_ErasePage(pageAddr) != HAL_OK)
    {
      flashErrorAddr = pageAddr;
      return UPLOAD_ERR_ERASE;
    }
  }
  return UPLOAD_OK;
}

/** Collect bytes; program a double word every time 8 have arrived. */
static void Flash_AddByte(uint8_t b)
{
  dwBuffer[dwCount++] = b;
  if (dwCount == sizeof(dwBuffer))
  {
    Flash_WriteDoubleWord();
    dwCount = 0;
  }
}

/** Flush the last partial double word (if the upload succeeded) and lock flash. */
static void Flash_EndUpload(void)
{
  if (uploadResult == UPLOAD_OK && dwCount > 0)
  {
    /* Pad with 0xFF (the erased value) so the final write is a full double word. */
    memset(&dwBuffer[dwCount], 0xFF, sizeof(dwBuffer) - dwCount);
    Flash_WriteDoubleWord();
  }
  dwCount = 0;

  if (flashUnlocked)
  {
    HAL_FLASH_Lock();
    flashUnlocked = 0;
  }
}

/* ---------------------------------------------------------------------------
 * Requirement 1: upload protocol
 *
 *   [4-byte image size, little-endian] [image bytes ...]
 *
 * The first byte to arrive while idle starts an upload. The size header
 * tells us where the image ends (no guessing, no fixed size), and lets us
 * reject an image that doesn't fit before touching flash. The idle timeout
 * only catches a host that stops sending part-way.
 * ------------------------------------------------------------------------- */

static void Upload_Start(void)
{
  blState       = BL_RECEIVING;
  headerCount   = 0;
  imageSize     = 0;
  bytesReceived = 0;
  uploadResult  = UPLOAD_OK;
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);    /* Blue LED on */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);  /* Clear old error */
}

static void Upload_HandleByte(uint8_t b)
{
  /* 1) Collect the size header. */
  if (headerCount < SIZE_HEADER_LEN)
  {
    sizeHeader[headerCount++] = b;
    if (headerCount == SIZE_HEADER_LEN)
    {
      imageSize = (uint32_t)sizeHeader[0]         | ((uint32_t)sizeHeader[1] << 8) |
                  ((uint32_t)sizeHeader[2] << 16) | ((uint32_t)sizeHeader[3] << 24);

      if (imageSize == 0U || imageSize > APP_MAX_SIZE)
      {
        uploadResult = UPLOAD_ERR_BAD_SIZE;   /* Flash is never touched */
      }
      else
      {
        uploadResult = Flash_BeginUpload(imageSize);   /* Erase before programming */
      }
      lastRxTick = HAL_GetTick();   /* Erasing can take a while - don't time out */
    }
    return;
  }

  /* 2) Image bytes. After an error, keep draining until the host stops
        sending; Upload_Finish() then reports the error. */
  if (uploadResult != UPLOAD_OK)
  {
    return;
  }

  Flash_AddByte(b);
  bytesReceived++;

  if (bytesReceived == imageSize)
  {
    Upload_Finish();   /* Every byte is here - done, no need to wait */
  }
}

/** Called when the image is complete, or when the host times out. */
static void Upload_Finish(void)
{
  if (uploadResult == UPLOAD_OK &&
      (headerCount < SIZE_HEADER_LEN || bytesReceived < imageSize))
  {
    uploadResult = UPLOAD_ERR_TIMEOUT;
  }

  Flash_EndUpload();   /* Writes the padded last double word, locks flash */

  blState = BL_IDLE;
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);   /* Blue LED off */

  char msg[64];
  switch (uploadResult)
  {
    case UPLOAD_OK:
      snprintf(msg, sizeof(msg), "OK: wrote %lu bytes at 0x%08lX\r\n",
               (unsigned long)imageSize, (unsigned long)APP_ADDRESS);
      break;
    case UPLOAD_ERR_BAD_SIZE:
      snprintf(msg, sizeof(msg), "ERROR: bad image size %lu (max %lu)\r\n",
               (unsigned long)imageSize, (unsigned long)APP_MAX_SIZE);
      break;
    case UPLOAD_ERR_TIMEOUT:
      if (headerCount < SIZE_HEADER_LEN)
      {
        snprintf(msg, sizeof(msg), "ERROR: timed out in size header\r\n");
      }
      else
      {
        snprintf(msg, sizeof(msg), "ERROR: timed out after %lu of %lu bytes\r\n",
                 (unsigned long)bytesReceived, (unsigned long)imageSize);
      }
      break;
    case UPLOAD_ERR_ERASE:
      snprintf(msg, sizeof(msg), "ERROR: erase failed at 0x%08lX\r\n",
               (unsigned long)flashErrorAddr);
      break;
    default:
      snprintf(msg, sizeof(msg), "ERROR: program failed at 0x%08lX\r\n",
               (unsigned long)flashErrorAddr);
      break;
  }
  SendStatus(msg);

  /* Requirement 2: once every byte has been written successfully, hand off
     control to the new application. On failure, light the red LED and stay
     in the bootloader so the user can retry. */
  if (uploadResult == UPLOAD_OK)
  {
    WaitForTxComplete();   /* Let the "OK" reply reach the PC before USB shuts down */
    JumpToApplication();
  }
  else
  {
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);   /* Red LED on */
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USB_DEVICE_Init();   /* Starts USB enumeration - your laptop will show a new
                              virtual COM port once this call returns. */

  /* Requirement 1: The bootloader sits in BL_IDLE until either the User
     button is pressed (Requirement 4 - launch the installed app) or bytes
     arrive on the USB COM port (a new image is coming). An upload is a
     4-byte size header followed by the image; see Upload_HandleByte(). */

  while (1)
  {
    /* Requirement 1, continued: CDC_Receive_FS() (usbd_cdc_if.c) copies each
       USB packet into a ring buffer; CDC_ReadByte() drains it here. */
    uint8_t rxByte;
    while (CDC_ReadByte(&rxByte))
    {
      if (blState == BL_IDLE)
      {
        Upload_Start();   /* First byte of a new upload */
      }
      lastRxTick = HAL_GetTick();
      Upload_HandleByte(rxByte);   /* Jumps to the app once the image is complete */
    }

    /* The host went quiet before sending everything it promised. */
    if (blState == BL_RECEIVING && (HAL_GetTick() - lastRxTick) > RX_IDLE_TIMEOUT_MS)
    {
      Upload_Finish();
    }

    /* Requirement 2 is handled by Flash_BeginUpload / Flash_AddByte /
       Flash_EndUpload above: exactly ceil(size / 2 KB) pages are erased up
       front, bytes are programmed as aligned double words starting at
       0x08010000, and the flash controller is locked again at the end. */

    /* TODO (Requirement 4): Check whether the User button (B1_Pin on GPIOC)
       is pressed. If it is, relocate the vector table with SCB->VTOR, reset
       the stack pointer using the application's initial MSP value, and
       branch to the application's reset handler at 0x08010000 - this does
       not require a completed firmware transfer first. */
    /* Ignored mid-upload so we never jump into a half-written image with the
       flash controller still unlocked. */
    if (blState == BL_IDLE &&
        HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET)   /* B1 is active-high */
    {
      JumpToApplication();
    }
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_9;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 71;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_7B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  HAL_PWREx_EnableVddIO2();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, USB_PowerSwitchOn_Pin|SMPS_V1_Pin|SMPS_EN_Pin|SMPS_SW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OverCurrent_Pin SMPS_PG_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin|SMPS_PG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_PowerSwitchOn_Pin SMPS_V1_Pin SMPS_EN_Pin SMPS_SW_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin|SMPS_V1_Pin|SMPS_EN_Pin|SMPS_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
