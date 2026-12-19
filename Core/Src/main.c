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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
#include "stdint.h"
#include "ov2640.h"

#define GS_NO_STDLIB
#include "grayskull.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
# define DEV_ADR (uint16_t) 0x30
#define MAX_STR_LEN 32
#define IMG_W        320
#define IMG_H        240
#define FRAME_BYTES  (IMG_W * IMG_H * 2)   /* RGB565 */
#define GRAY_BYTES   (IMG_W * IMG_H)
#define EDGE_THRESH  100 // will need to change

__attribute__((section(".camera_buf"), aligned(32)))
static uint8_t frame_buf[FRAME_BYTES];

// edge detection
static uint8_t gray_buf[GRAY_BYTES];
static uint8_t edge_buf[GRAY_BYTES];

// frame count
static uint32_t start = 0;
static uint32_t frame_count = 0;
static volatile uint32_t now = 0;
static volatile uint32_t time_elapsed = 0;
static volatile float fps = 0;
static volatile uint8_t tick_500ms;
static volatile uint32_t last_count = 0;
static volatile uint32_t last_tick  = 0;

// transfer buffer
static volatile char tx[MAX_STR_LEN];

// data transfer header
static const uint8_t sync_hdr[4] = {0xAA, 0x55, 0xAA, 0x55}; // 4 byte header to keep python aligned
static const uint8_t fps_header[4]   = {0xAA, 0x55, 0xAA, 0x66};


static volatile uint8_t  frame_done  = 0;   /* 1 = done, 2 = error */
static volatile uint32_t vsync_count = 0;
static volatile uint32_t line_count  = 0;

void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *h) { frame_done = 1; }
void HAL_DCMI_VsyncEventCallback(DCMI_HandleTypeDef *h) { vsync_count++; }
void HAL_DCMI_LineEventCallback(DCMI_HandleTypeDef *h)  { line_count++; }
void HAL_DCMI_ErrorCallback(DCMI_HandleTypeDef *h)      { frame_done = 2; }
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

__IO uint32_t BspButtonState = BUTTON_RELEASED;

DCMI_HandleTypeDef hdcmi;
DMA_HandleTypeDef hdma_dcmi;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim7;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
uint32_t i = 0;

// Benchmarking 
volatile uint32_t processing_time = 0;
volatile float average_time = 0;
uint32_t total_time = 0;
volatile uint32_t benchmark_count = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_DCMI_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM7_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static volatile uint32_t dcmi_err = 0, dma_err = 0;

static void calculate_fps(void) {
	  static const uint8_t fps_header[4] = {0xAA, 0x55, 0xAA, 0x66};
	  char tx[MAX_STR_LEN];

	  // gets the current tick and calculates difference with previous tick
	  uint32_t now = HAL_GetTick();
	  uint32_t dt  = now - last_tick;
	  if (dt == 0) return;

	  // counts the change in frame count
	  uint32_t frames = frame_count - last_count;
	  last_count = frame_count;
	  last_tick  = now;

	  // calculate the fps
      uint32_t fps_x100 = (frames * 100000u) / dt;
      int n = snprintf(tx, sizeof(tx), "fps: %lu.%02lu", (unsigned long)(fps_x100 / 100), (unsigned long)(fps_x100 % 100));
      if (n <= 0) return;
      uint8_t len8 = (uint8_t)n;

      HAL_UART_Transmit(&huart3, (uint8_t *)fps_header, 4, HAL_MAX_DELAY);
      HAL_UART_Transmit(&huart3, &len8, 1, HAL_MAX_DELAY);
      HAL_UART_Transmit(&huart3, (uint8_t *)tx, len8, HAL_MAX_DELAY);
}

static int capture_frame(void)
{
  // fill frame with default values and cleans data in dcache
//  memset(frame_buf, 0xAA, FRAME_BYTES);
//  SCB_CleanDCache_by_Addr((uint32_t *)frame_buf, FRAME_BYTES);

  // stop any previous DCMI capture and start new DCMI DMA
  frame_done = 0;
  HAL_DCMI_Stop(&hdcmi);
  if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT, (uint32_t)frame_buf, FRAME_BYTES / 4) != HAL_OK) {
	  return -1;
  }


  //__HAL_DCMI_ENABLE_IT(&hdcmi, DCMI_IT_LINE | DCMI_IT_VSYNC); //For debugging

  // checks if frame is captured in 2000 timer ticks
  uint32_t t0 = HAL_GetTick();
  while (!frame_done && (HAL_GetTick() - t0) < 2000) {

  }

  // error check assignment
  dcmi_err = hdcmi.ErrorCode;
  dma_err  = hdma_dcmi.ErrorCode;

  //stop DCMI capture if there's an error
  if (!frame_done)
  {
	  HAL_DCMI_Stop(&hdcmi);
  }

  // forces clean update of d cache
  SCB_InvalidateDCache_by_Addr((uint32_t *)frame_buf, FRAME_BYTES);
  return (frame_done == 1) ? 0 : -1;
}
__attribute__((optimize("O3")))
static void rgb565_to_gray(const uint8_t *src_rgb565, uint8_t *dst_gray)
{
	/* TODO:
	   * 1. Loop over all pixels (i = 0 to w * h - 1).
	   * 2. Reconstruct the 16-bit pixel from 2 bytes (remember OV2640 is big-endian:
	   *    high byte is src_rgb565[2*i], low byte is src_rgb565[2*i + 1]).
	   * 3. Unpack R (5 bits), G (6 bits), B (5 bits) and scale each to 0..255
	   *    (same bit-shifts used in read_image.py).
	   * 4. Convert to 8-bit luminance using integer math (avoid floats):
	   *      standard:  (77 * r + 150 * g + 29 * b) >> 8
	   *      or fast:   (r + 2 * g + b) >> 2
	   * 5. Store result in dst_gray[i].
	   */


	for (int i = 0; i < GRAY_BYTES - 1; i++) {
		// each pixel goes as R (5 bits), G (6 bits), B (5 bits)
		uint16_t pixel = ((uint16_t)src_rgb565[2 * i] << 8) | src_rgb565[2 * i + 1]; // combine the two bytes

		// now seperate the colors

		uint32_t r = ((pixel >> 11) & 0x1F) << 3;
		uint32_t g = ((pixel >> 5) & 0x1F) << 2;
		uint32_t b = ((pixel) & 0x1F) << 3;

		// now use the formula and keep whole numbers so cpu has easier time

		dst_gray[i] = (uint8_t)((77 * r + 150 * g + 29 * b) >> 8);
	}
}

__attribute__((optimize("O3")))
static void sobel_edges(const uint8_t *src_gray, uint8_t *dst_edge)
{
  /* TODO:
   * 1. Clear dst_edge (or explicitly set the 1-pixel border rows/cols to 0).
   * 2. Nested loops for interior pixels:
   *      y from 1 to (h - 2)
   *      x from 1 to (w - 2)
   * 3. For each (x, y), read the 3x3 neighborhood from src_gray
   *    (index helper: src_gray[y * w + x]).
   * 4. Compute signed int32_t gx and gy using the kernels above.
   * 5. Compute gradient magnitude:
   *      - Fast MCU approximation (L1 norm): abs(gx) + abs(gy)
   *      - Avoid sqrtf() unless you specifically need exact Euclidean magnitude.
   * 6. Output either:
   *      - Grayscale edge strength: clamp mag to 255
   *      - Binary edge map: (mag > EDGE_THRESH) ? 255 : 0
   * 7. Write to dst_edge[y * w + x].
   */
	memset(dst_edge, 0, GRAY_BYTES);

	  for (uint32_t y = 1; y < (IMG_H - 1); y++)
	  {
		uint32_t row_prev = (y - 1) * IMG_W;
		uint32_t row_curr = y * IMG_W;
		uint32_t row_next = (y + 1) * IMG_W;

		for (uint32_t x = 1; x < (IMG_W - 1); x++)
		{
		  int32_t p00 = src_gray[row_prev + (x - 1)];
		  int32_t p01 = src_gray[row_prev + x];
		  int32_t p02 = src_gray[row_prev + (x + 1)];

		  int32_t p10 = src_gray[row_curr + (x - 1)];
		  int32_t p12 = src_gray[row_curr + (x + 1)];

		  int32_t p20 = src_gray[row_next + (x - 1)];
		  int32_t p21 = src_gray[row_next + x];
		  int32_t p22 = src_gray[row_next + (x + 1)];

		  int32_t gx = (-p00 + p02) - (2 * p10) + (2 * p12) - p20 + p22;
		  int32_t gy = -p00 - (2 * p01) - p02 + p20 + (2 * p21) + p22;

		  int32_t abs_gx = (gx < 0) ? -gx : gx;
		  int32_t abs_gy = (gy < 0) ? -gy : gy;
		  int32_t mag = abs_gx + abs_gy;

		  /* Binary edge map; swap to clamped mag if you want grayscale edge strength */
		  dst_edge[row_curr + x] = (mag > EDGE_THRESH) ? 255U : 0U;
		}
	  }
}

// 3x3 convolution helper
__attribute__((optimize("O3")))
static int kernel_response(const uint8_t *src_gray, int x, int y, const int kernel[3][3]) {
  int sum = 0;
  for (int dy = -1; dy <= 1; dy++) {
    for (int dx = -1; dx <= 1; dx++) {
      int pixel = src_gray[(y + dy) * IMG_W + (x + dx)];
      sum += pixel * kernel[dy + 1][dx + 1];
    }
  }
  return sum;
}

// Prewitt
__attribute__((optimize("O3")))
static void prewitt_edges(const uint8_t *src_gray, uint8_t *dst_edge) {
  const int kernel_x[3][3] = {
    {-1, 0, 1},
    {-1, 0, 1},
    {-1, 0, 1}
  };
  const int kernel_y[3][3] = {
    {-1, -1, -1},
    { 0,  0,  0},
    { 1,  1,  1}
  };
  memset(dst_edge, 0, GRAY_BYTES);
  for (uint32_t y = 1; y < (IMG_H - 1); y++) {
    for (uint32_t x = 1; x < (IMG_W - 1); x++) {
      int gx = kernel_response(src_gray, x, y, kernel_x);
      int gy = kernel_response(src_gray, x, y, kernel_y);
      int mag = abs(gx) + abs(gy);
      dst_edge[y * IMG_W + x] = (mag > EDGE_THRESH) ? 255U : 0U;
    }
  }
}

// Roberts
__attribute__((optimize("O3")))
static void roberts_edges(const uint8_t *src_gray, uint8_t *dst_edge) {
  memset(dst_edge, 0, GRAY_BYTES);
  for (uint32_t y = 0; y < (IMG_H - 1); y++) {
    for (uint32_t x = 0; x < (IMG_W - 1); x++) {
      int p00 = src_gray[y * IMG_W + x];
      int p01 = src_gray[y * IMG_W + x + 1];
      int p10 = src_gray[(y + 1) * IMG_W + x];
      int p11 = src_gray[(y + 1) * IMG_W + x + 1];
      int gx = p00 - p11;
      int gy = p01 - p10;
      int mag = abs(gx) + abs(gy);
      dst_edge[y * IMG_W + x] = (mag > EDGE_THRESH) ? 255U : 0U;
    }
  }
}

// Laplacian
__attribute__((optimize("O3")))
static void laplacian_edges(const uint8_t *src_gray, uint8_t *dst_edge) {
  const int kernel[3][3] = {
    {0,  1, 0},
    {1, -4, 1},
    {0,  1, 0}
  };
  memset(dst_edge, 0, GRAY_BYTES);
  for (uint32_t y = 1; y < (IMG_H - 1); y++) {
    for (uint32_t x = 1; x < (IMG_W - 1); x++) {
      int mag = abs(kernel_response(src_gray, x, y, kernel));
      dst_edge[y * IMG_W + x] = (mag > EDGE_THRESH) ? 255U : 0U;
    }
  }
}

// Blur ------------------------------------------------------------------------
__attribute__((optimize("O3")))
static void apply_kernel(const uint8_t *src_gray, uint8_t *dst_edge, const int kernel[3][3], int divisor) {
  memcpy(dst_edge, src_gray, GRAY_BYTES);
  for (uint32_t y = 1; y < (IMG_H - 1); y++) {
    for (uint32_t x = 1; x < (IMG_W - 1); x++) {
      int value = kernel_response(src_gray, x, y, kernel);
      value /= divisor;
      dst_edge[y * IMG_W + x] = (uint8_t)value;
    }
  }
}

// Box blur 
__attribute__((optimize("O3")))
static void box_blur(const uint8_t *src_gray, uint8_t *dst_edge) {
  const int kernel[3][3] = {
    {1, 1, 1},
    {1, 1, 1},
    {1, 1, 1}
  };
  apply_kernel(src_gray, dst_edge, kernel, 9);
}

// Gaussian blur
__attribute__((optimize("O3")))
static void gaussian_blur(const uint8_t *src_gray, uint8_t *dst_edge) {
  const int kernel[3][3] = {
    {1, 2, 1},
    {2, 4, 2},
    {1, 2, 1}
  };
  apply_kernel(src_gray, dst_edge, kernel, 16);
}

// Library ---------------------------------------------------------------------
// Library Sobel
__attribute__((optimize("O3")))
static void library_sobel(uint8_t *src_gray, uint8_t *dst_edge) {
  struct gs_image input = {IMG_W, IMG_H, src_gray};
  struct gs_image output = {IMG_W, IMG_H, dst_edge};
  memset(dst_edge, 0, GRAY_BYTES);
  gs_sobel(output, input);
  gs_threshold(output, EDGE_THRESH / 2);
}

// Library box blur
__attribute__((optimize("O3")))
static void library_box_blur(uint8_t *src_gray, uint8_t *dst_edge) {
  struct gs_image input = {IMG_W, IMG_H, src_gray};
  struct gs_image output = {IMG_W, IMG_H, dst_edge};
  gs_blur(output, input, 1);
}

// Library Gaussian blur
__attribute__((optimize("O3")))
static void library_gaussian_blur(uint8_t *src_gray, uint8_t *dst_edge) {
  struct gs_image input = {IMG_W, IMG_H, src_gray};
  struct gs_image output = {IMG_W, IMG_H, dst_edge};
  gs_filter(output, input, gs_blur_gaussian, 16);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	SCB_EnableICache();
	SCB_EnableDCache();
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
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_DCMI_Init();
  MX_I2C1_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  uint16_t cam_id = ov2640_ReadID(0x60);  // get camera id
  if (cam_id != 0x26) Error_Handler(); // check if camera ID is correct

  // initialize camera register table
  ov2640_Init(0x60, CAMERA_R320x240);

  CAMERA_IO_Write(0x60, 0xFF, 0x00);   // reset image mode
  CAMERA_IO_Write(0x60, 0xDA, 0x08);   // set image mode to RGB 565

  HAL_Delay(300);
  __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);


  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_YELLOW);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* USER CODE BEGIN BSP */

  /* -- Sample board code to send message over COM1 port ---- */
//  printf("Welcome to STM32 world !\n\r");

  /* -- Sample board code to switch on leds ---- */
  BSP_LED_On(LED_GREEN);
  BSP_LED_On(LED_YELLOW);
  BSP_LED_On(LED_RED);


  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_TIM_Base_Start_IT(&htim7);
  start = HAL_GetTick();
  while (1)
  {

    /* -- Sample board code for User push-button in interrupt mode ---- */
	  if (capture_frame() == 0)
	      {
	        rgb565_to_gray(frame_buf, gray_buf);
          // memcpy(edge_buf, gray_buf, GRAY_BYTES);
          uint32_t start_time = HAL_GetTick();

          // Custom Edge Detection 
//	        sobel_edges(gray_buf, edge_buf);
//          prewitt_edges(gray_buf, edge_buf);
//          roberts_edges(gray_buf, edge_buf);
//          laplacian_edges(gray_buf, edge_buf);
          
          // Custom Noise Reduction
//          box_blur(gray_buf, edge_buf);
//          gaussian_blur(gray_buf, edge_buf);

          // Library Implementation 
//          library_sobel(gray_buf, edge_buf);
//          library_box_blur(gray_buf, edge_buf);
//          library_gaussian_blur(gray_buf, edge_buf);

          // Calculate processing time
          processing_time = HAL_GetTick() - start_time;

          // Calculate average
          if (benchmark_count < 50) {
            total_time += processing_time;
            benchmark_count++;
            average_time = (float)total_time / benchmark_count;
          }

	        HAL_UART_Transmit(&huart3, (uint8_t *)sync_hdr, 4, HAL_MAX_DELAY);

	        uint32_t offset = 0;
	        while (offset < GRAY_BYTES)
	        {
	          uint16_t chunk = (GRAY_BYTES - offset > 32768) ? 32768 : (uint16_t)(GRAY_BYTES - offset);
	          HAL_UART_Transmit(&huart3, &edge_buf[offset], chunk, HAL_MAX_DELAY);
	          offset += chunk;
	        }
	        BSP_LED_Toggle(LED_GREEN);
	        frame_count++;
	      }

	  if (tick_500ms)
	  {
	    tick_500ms = 0;
	    calculate_fps();
	  }



    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 50;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_HSI, RCC_MCODIV_4);
}

/**
  * @brief DCMI Initialization Function
  * @param None
  * @retval None
  */
static void MX_DCMI_Init(void)
{

  /* USER CODE BEGIN DCMI_Init 0 */

  /* USER CODE END DCMI_Init 0 */

  /* USER CODE BEGIN DCMI_Init 1 */

  /* USER CODE END DCMI_Init 1 */
  hdcmi.Instance = DCMI;
  hdcmi.Init.SynchroMode = DCMI_SYNCHRO_HARDWARE;
  hdcmi.Init.PCKPolarity = DCMI_PCKPOLARITY_RISING;
  hdcmi.Init.VSPolarity = DCMI_VSPOLARITY_LOW;
  hdcmi.Init.HSPolarity = DCMI_HSPOLARITY_LOW;
  hdcmi.Init.CaptureRate = DCMI_CR_ALL_FRAME;
  hdcmi.Init.ExtendedDataMode = DCMI_EXTEND_DATA_8B;
  hdcmi.Init.JPEGMode = DCMI_JPEG_DISABLE;
  hdcmi.Init.ByteSelectMode = DCMI_BSM_ALL;
  hdcmi.Init.ByteSelectStart = DCMI_OEBS_ODD;
  hdcmi.Init.LineSelectMode = DCMI_LSM_ALL;
  hdcmi.Init.LineSelectStart = DCMI_OELS_ODD;
  if (HAL_DCMI_Init(&hdcmi) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DCMI_Init 2 */

  /* USER CODE END DCMI_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10C0ECFF;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 20000 - 1;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 65535;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 2000000;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF0_MCO;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
	  tick_500ms = 1 ;
  }
}
/* USER CODE END 4 */

/**
  * @brief BSP Push Button callback
  * @param Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    BspButtonState = BUTTON_PRESSED;
  }
}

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
