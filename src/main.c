#include "stm32f1xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* ================= PARÁMETROS DE CALIBRACIÓN Y ESCALA ================= */
#define CAUDAL_MAX_ML_MIN   185      // Calibrar: mL bombeados en 1 min al 100%
#define FREQ_MAX_HZ         5600    // 8000 Hz @ 1/16 microstep = 150 RPM (100%)
#define PASO_RAMPA_HZ       160     // Cambio de frec. cada 20ms (Rampa 0-100% en 1 seg)
#define UART_RX_BUF_SIZE    32

/* ================= ESTRUCTURAS DE COMUNICACIÓN (IPC) ================= */
typedef enum {
	CMD_STOP = 0,
		CMD_RUN_CONT,
		CMD_RUN_PASOS,
		CMD_SET_PCT
} MotorCmdType_t;

typedef struct {
	MotorCmdType_t tipo;
	uint8_t  porcentaje;     // 0 a 100 %
	uint32_t pasos_objetivo; // Cantidad exacta de micropasos (1 vuelta = 3200 @ 1/16)
} MotorCommand_t;

typedef struct {
	uint8_t  porcentaje_actual; // Velocidad real en rampa (0-100%)
	uint8_t  porcentaje_set;    // Consigna activa (0-100%)
	uint8_t  en_marcha;         // 1 = RUN, 0 = STOP
	uint8_t  modo_pasos;        // 1 = ejecutando cantidad fija de pasos
	uint32_t pasos_restantes;   // Pasos faltantes en modo pasos
} MotorStatus_t;

/* ================= HANDLES DE FREERTOS ================= */
QueueHandle_t     xMotorQueue;
QueueHandle_t     xStatusMailbox;
SemaphoreHandle_t xUART_RxSemaphore;

/* ================= BUFFERS PRIVADOS DE ISR ================= */
static char              uart_rx_buf[UART_RX_BUF_SIZE];
static volatile uint8_t  uart_rx_idx     = 0;
static volatile uint8_t  uart_line_ready = 0;

static volatile uint32_t g_isr_pasos_restantes = 0;
static volatile uint8_t  g_isr_modo_pasos      = 0;

static uint8_t lcd_i2c_addr = 0x27; // Se autodetecta en el init (0x27 o 0x3F)

/* ================= RELOJ A 72 MHz (HSE 8MHz x 9) ================= */
void SystemClock_72MHz_Init(void) {
	RCC->CR |= RCC_CR_HSEON;
	while (!(RCC->CR & RCC_CR_HSERDY));
	
	FLASH->ACR |= FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;
	RCC->CFGR |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_PPRE1_DIV2;
	RCC->CFGR |= RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL9;
	
	RCC->CR |= RCC_CR_PLLON;
	while (!(RCC->CR & RCC_CR_PLLRDY));
	
	RCC->CFGR &= ~RCC_CFGR_SW;
	RCC->CFGR |= RCC_CFGR_SW_PLL;
	while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);
}

/* ================= INICIALIZACIÓN DE HARDWARE (MAPA PCB) ================= */
void Hardware_PCB_Init(void) {
	RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN
		| RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN;
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_I2C1EN;
	
	/* --- PUERTO A: Driver A4988, Test Points y USART1 ---
	* PA0: MOT_DIR (Out PP 2MHz)
	* PA1: MOT_STEP / TIM2_CH2 (AF Push-Pull 50MHz)
	* PA2..PA4: MS3, MS2, MS1 (Out PP 2MHz)
	* PA5: MOT_EN (Out PP 2MHz, activo en bajo)
	* PA6: TP_MOTOR, PA7: TP_HMI (Out PP 2MHz)
	* PA9: USART1_TX (AF Push-Pull 50MHz)
	* PA10: USART1_RX (Input Pull-Up)
	*/
	GPIOA->CRL = 0x222222B2;
	GPIOA->CRH &= ~(0x00000FF0);
	GPIOA->CRH |=  (0x000008B0);
	GPIOA->ODR |= GPIO_ODR_ODR10; // Pull-up en RX para evitar ruido si se desconecta USB-TTL
	
	// Micropaso 1/16 (PA2..PA4 en alto) y Driver apagado al inicio (PA5 en alto)
	GPIOA->BSRR = GPIO_BSRR_BS2 | GPIO_BSRR_BS3 | GPIO_BSRR_BS4 | GPIO_BSRR_BS5;
	GPIOA->BSRR = GPIO_BSRR_BR0 | GPIO_BSRR_BR6 | GPIO_BSRR_BR7;
	
	/* --- PUERTO B: Botones (PB1, PB10, PB11) e I2C1 (PB6=SCL, PB7=SDA) --- */
	GPIOB->CRL &= ~(0xFF0000F0);
	GPIOB->CRL |=  (0xFF000080);
	GPIOB->CRH &= ~(0x0000FF00);
	GPIOB->CRH |=  (0x00008800);
	GPIOB->ODR |= GPIO_ODR_ODR1 | GPIO_ODR_ODR10 | GPIO_ODR_ODR11;
	
	/* --- PUERTO C: LED PC13 --- */
	GPIOC->CRH &= ~(0x00F00000);
	GPIOC->CRH |=  (0x00200000);
	GPIOC->BSRR = GPIO_BSRR_BS13;
	
	/* --- TIM2: Pulsos STEP por Hardware en PA1 (PWM Modo 2 para corte exacto al paso) --- */
	TIM2->PSC = 71;               // 72 MHz / 72 = 1 MHz (1 tick = 1 us)
	TIM2->ARR = 1000;
	TIM2->CCR2 = 10;              // Bajo 10 us -> flanco ascendente en CNT=10 -> bajo en ARR
	TIM2->CCMR1 = (7U << 12) | TIM_CCMR1_OC2PE; // PWM Modo 2 en CH2 con preload
	TIM2->CCER |= TIM_CCER_CC2E;
	TIM2->CR1  |= TIM_CR1_ARPE;
	
	/* --- I2C1: 100 kHz Standard Mode (APB1 = 36 MHz) --- */
	I2C1->CR1 |= I2C_CR1_SWRST;
	I2C1->CR1 &= ~I2C_CR1_SWRST;
	I2C1->CR2 = 36;
	I2C1->CCR = 180;
	I2C1->TRISE = 37;
	I2C1->CR1 |= I2C_CR1_PE;
	
	/* --- USART1: 115200 bps, 8N1, Interrupción RXNE (APB2 = 72 MHz) --- */
	USART1->BRR = 625;            // 72 MHz / 115200 = 625 exacto (0% error)
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
	
	/* --- NVIC: Prioridades compatibles con FreeRTOS (>= MAX_SYSCALL_INTERRUPT_PRIORITY) --- */
	NVIC_SetPriorityGrouping(3);  // 4 bits de preemption, 0 de subprioridad
	NVIC_SetPriority(USART1_IRQn, 6);
	NVIC_EnableIRQ(USART1_IRQn);
	NVIC_SetPriority(TIM2_IRQn, 6);
	NVIC_EnableIRQ(TIM2_IRQn);
}

/* ================= RUTINAS DE INTERRUPCIÓN (ISRs) ================= */
void TIM2_IRQHandler(void) {
	if (TIM2->SR & TIM_SR_UIF) {
		TIM2->SR = ~TIM_SR_UIF;
		if (g_isr_modo_pasos && g_isr_pasos_restantes > 0) {
			g_isr_pasos_restantes--;
			if (g_isr_pasos_restantes == 0) {
				TIM2->CR1 &= ~TIM_CR1_CEN; // Corte exacto en el último pulso (PA1 en bajo)
			}
		}
	}
}

void USART1_IRQHandler(void) {
	uint32_t sr = USART1->SR;
	if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
		char c = (char)(USART1->DR & 0xFF); // Leer DR limpia RXNE y ORE
		
		if (uart_line_ready) return; // Esperar a que vTaskUART consuma la línea previa
		
		if (c == '\r' || c == '\n') {
			if (uart_rx_idx > 0) {
				uart_rx_buf[uart_rx_idx] = '\0';
				uart_rx_idx = 0;
				uart_line_ready = 1;
				
				BaseType_t xHigherPriorityTaskWoken = pdFALSE;
				xSemaphoreGiveFromISR(xUART_RxSemaphore, &xHigherPriorityTaskWoken);
				portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
			}
		} else if (uart_rx_idx < (UART_RX_BUF_SIZE - 1)) {
			uart_rx_buf[uart_rx_idx++] = c;
		}
	}
}

/* ================= UTILIDADES UART Y FORMATO (SIN SPRINTF) ================= */
void UART1_SendChar(char c) {
	while (!(USART1->SR & USART_SR_TXE));
	USART1->DR = (uint8_t)c;
}

void UART1_SendString(const char *s) {
	while (*s) UART1_SendChar(*s++);
}

void UART1_SendUInt(uint32_t val) {
	char buf[11];
	int i = 0;
	if (val == 0) {
		UART1_SendChar('0');
		return;
	}
	while (val > 0 && i < 10) {
		buf[i++] = '0' + (val % 10);
		val /= 10;
	}
	while (i > 0) UART1_SendChar(buf[--i]);
}

void Format_UInt(char *buf, uint32_t val, uint8_t width) {
	for (int i = (int)width - 1; i >= 0; i--) {
		if (val > 0 || i == (int)width - 1) {
			buf[i] = '0' + (val % 10);
			val /= 10;
		} else {
			buf[i] = ' ';
		}
	}
}

uint8_t Str_StartsWith(const char *str, const char *prefix) {
	while (*prefix) {
		if (*str++ != *prefix++) return 0;
	}
	return 1;
}

uint32_t Parse_UInt(const char *s) {
	uint32_t val = 0;
	while (*s == ' ') s++;
	while (*s >= '0' && *s <= '9') {
		val = (val * 10UL) + (uint32_t)(*s - '0');
		s++;
	}
	return val;
}

/* ================= DRIVER I2C + LCD 16x2 (CON TIMEOUT) ================= */
uint8_t I2C1_WriteByte(uint8_t addr, uint8_t data) {
	uint32_t timeout = 10000;
	while ((I2C1->SR2 & I2C_SR2_BUSY) && --timeout);
	if (!timeout) return 0;
	
	I2C1->CR1 |= I2C_CR1_START;
	timeout = 10000;
	while (!(I2C1->SR1 & I2C_SR1_SB) && --timeout);
	if (!timeout) return 0;
	
	I2C1->DR = (uint8_t)(addr << 1);
	timeout = 10000;
	while (!(I2C1->SR1 & (I2C_SR1_ADDR | I2C_SR1_AF)) && --timeout);
	if (!timeout || (I2C1->SR1 & I2C_SR1_AF)) {
		I2C1->SR1 &= ~I2C_SR1_AF;
		I2C1->CR1 |= I2C_CR1_STOP;
		return 0;
	}
	(void)I2C1->SR1;
	(void)I2C1->SR2;
	
	I2C1->DR = data;
	timeout = 10000;
	while (!(I2C1->SR1 & I2C_SR1_BTF) && --timeout);
	
	I2C1->CR1 |= I2C_CR1_STOP;
	return 1;
}

void LCD_SendNibble(uint8_t nibble, uint8_t rs) {
	uint8_t byte = (nibble & 0xF0) | 0x08 | (rs ? 0x01 : 0x00);
	I2C1_WriteByte(lcd_i2c_addr, byte | 0x04);
	for (volatile int i = 0; i < 300; i++);
	I2C1_WriteByte(lcd_i2c_addr, byte & ~0x04);
	for (volatile int i = 0; i < 300; i++);
}

void LCD_SendByte(uint8_t val, uint8_t rs) {
	LCD_SendNibble(val & 0xF0, rs);
	LCD_SendNibble((val << 4) & 0xF0, rs);
}

void LCD_Init(void) {
	vTaskDelay(pdMS_TO_TICKS(50));
	if (!I2C1_WriteByte(0x27, 0x08)) {
		lcd_i2c_addr = 0x3F;
	}
	LCD_SendNibble(0x30, 0); vTaskDelay(pdMS_TO_TICKS(5));
	LCD_SendNibble(0x30, 0); vTaskDelay(pdMS_TO_TICKS(2));
	LCD_SendNibble(0x30, 0); vTaskDelay(pdMS_TO_TICKS(2));
	LCD_SendNibble(0x20, 0); vTaskDelay(pdMS_TO_TICKS(2));
	
	LCD_SendByte(0x28, 0);
	LCD_SendByte(0x0C, 0);
	LCD_SendByte(0x06, 0);
	LCD_SendByte(0x01, 0);
	vTaskDelay(pdMS_TO_TICKS(3));
}

void LCD_PrintAt(uint8_t fila, uint8_t col, const char *str) {
	LCD_SendByte((fila == 0 ? 0x80 : 0xC0) + col, 0);
	while (*str) {
		LCD_SendByte((uint8_t)(*str++), 1);
	}
}

/* ================= TAREA 1: CONTROL DE MOTOR Y PASOS (PRIO 3 - ALTA) ================= */
void vTaskMotorControl(void *pvParameters) {
	MotorCommand_t cmd;
	MotorStatus_t  status = { 0, 50, 0, 0, 0 };
	
	uint8_t  set_pct       = 50;
	uint8_t  en_marcha     = 0;
	uint8_t  modo_pasos    = 0;
	uint32_t freq_actual   = 0;
	uint32_t freq_objetivo = 0;
	
	GPIOA->BSRR = GPIO_BSRR_BS0; // Dirección fija (cambiar a BR0 si gira al revés)
	xQueueOverwrite(xStatusMailbox, &status);
	
	TickType_t xLastWakeTime = xTaskGetTickCount();
	
	for (;;) {
		GPIOA->BSRR = GPIO_BSRR_BS6; // TP_MOTOR (PA6) ALTO: inicio de ventana de cómputo
		
		// 1. Procesar todos los comandos entrantes sin bloquear
		while (xQueueReceive(xMotorQueue, &cmd, 0) == pdPASS) {
			switch (cmd.tipo) {
			case CMD_STOP:
				taskENTER_CRITICAL();
				TIM2->DIER &= ~TIM_DIER_UIE;
				g_isr_modo_pasos = 0;
				g_isr_pasos_restantes = 0;
				taskEXIT_CRITICAL();
				modo_pasos = 0;
				en_marcha  = 0;
				break;
				
			case CMD_SET_PCT:
				set_pct = (cmd.porcentaje <= 100) ? cmd.porcentaje : 100;
				if (set_pct == 0 && !modo_pasos) en_marcha = 0;
				break;
				
			case CMD_RUN_CONT:
				if (cmd.porcentaje <= 100 && cmd.porcentaje > 0) {
					set_pct = cmd.porcentaje;
				}
				taskENTER_CRITICAL();
				TIM2->DIER &= ~TIM_DIER_UIE;
				g_isr_modo_pasos = 0;
				g_isr_pasos_restantes = 0;
				taskEXIT_CRITICAL();
				modo_pasos = 0;
				en_marcha  = (set_pct > 0) ? 1 : 0;
				break;
				
			case CMD_RUN_PASOS:
				if (cmd.pasos_objetivo > 0) {
					if (cmd.porcentaje > 0 && cmd.porcentaje <= 100) {
						set_pct = cmd.porcentaje;
					} else if (set_pct == 0) {
						set_pct = 50; // Velocidad por defecto si estaba en 0%
					}
					taskENTER_CRITICAL();
					TIM2->DIER &= ~TIM_DIER_UIE;
					g_isr_pasos_restantes = cmd.pasos_objetivo;
					g_isr_modo_pasos = 1;
					TIM2->SR = ~TIM_SR_UIF;
					TIM2->DIER |= TIM_DIER_UIE;
					taskEXIT_CRITICAL();
					modo_pasos = 1;
					en_marcha  = 1;
				}
				break;
			}
		}
		
		// 2. Determinar frecuencia objetivo según modo (Continuo vs Pasos)
		uint32_t rest = g_isr_pasos_restantes;
		
		if (modo_pasos) {
			if (rest == 0) {
				// La ISR de TIM2 completó exactamente el último paso
				taskENTER_CRITICAL();
				TIM2->DIER &= ~TIM_DIER_UIE;
				g_isr_modo_pasos = 0;
				taskEXIT_CRITICAL();
				modo_pasos    = 0;
				en_marcha     = 0;
				freq_actual   = 0;
				freq_objetivo = 0;
			} else {
				// Pasos necesarios para frenar suavemente desde freq_actual + 1 tick de margen
				uint32_t pasos_frenado = ((freq_actual * freq_actual) / 16000UL) + (freq_actual / 50UL);
				if (rest <= pasos_frenado) {
					freq_objetivo = PASO_RAMPA_HZ; // Desacelerar hasta velocidad mínima (160 Hz)
				} else {
					freq_objetivo = ((uint32_t)set_pct * FREQ_MAX_HZ) / 100;
					if (freq_objetivo < PASO_RAMPA_HZ) freq_objetivo = PASO_RAMPA_HZ;
				}
			}
		} else {
			freq_objetivo = (en_marcha && set_pct > 0)
				? (((uint32_t)set_pct * FREQ_MAX_HZ) / 100)
				: 0;
		}
		
		// 3. Actualizar rampa lineal (pasos de 160 Hz cada 20 ms exactos)
		if (freq_actual < freq_objetivo) {
			freq_actual += PASO_RAMPA_HZ;
			if (freq_actual > freq_objetivo) freq_actual = freq_objetivo;
		} else if (freq_actual > freq_objetivo) {
			if (freq_actual > PASO_RAMPA_HZ) freq_actual -= PASO_RAMPA_HZ;
			else freq_actual = 0;
		}
		
		// 4. Aplicar al hardware (TIM2 + A4988) protegiendo contra corte simultáneo de la ISR
		taskENTER_CRITICAL();
		uint8_t habilitar_salida = (freq_actual > 0) && (!modo_pasos || g_isr_pasos_restantes > 0);
		if (habilitar_salida) {
			uint32_t nuevo_arr = (1000000UL / freq_actual) - 1;
			GPIOA->BSRR = GPIO_BSRR_BR5;  // MOT_EN en bajo (Habilita A4988)
			GPIOC->BSRR = GPIO_BSRR_BR13; // LED PC13 encendido
			
			TIM2->ARR = nuevo_arr;
			if (!(TIM2->CR1 & TIM_CR1_CEN)) {
				TIM2->EGR = TIM_EGR_UG;   // Cargar ARR en registro sombra
				TIM2->SR  = ~TIM_SR_UIF;  // Limpiar bandera generada por UG
				TIM2->CNT = 0;
				TIM2->CR1 |= TIM_CR1_CEN;
			}
		} else {
			TIM2->CR1 &= ~TIM_CR1_CEN;
			GPIOA->BSRR = GPIO_BSRR_BS5;  // MOT_EN en alto (Apaga A4988)
			GPIOC->BSRR = GPIO_BSRR_BS13; // LED PC13 apagado
			if (modo_pasos && g_isr_pasos_restantes == 0) {
				TIM2->DIER &= ~TIM_DIER_UIE;
				g_isr_modo_pasos = 0;
				modo_pasos  = 0;
				en_marcha   = 0;
				freq_actual = 0;
			}
		}
		status.pasos_restantes = g_isr_pasos_restantes;
		taskEXIT_CRITICAL();
		
		// 5. Publicar estado atómico en Mailbox para HMI y UART
		status.porcentaje_actual = (uint8_t)((freq_actual * 100) / FREQ_MAX_HZ);
		status.porcentaje_set    = set_pct;
		status.en_marcha         = (freq_actual > 0) ? 1 : 0;
		status.modo_pasos        = modo_pasos;
		xQueueOverwrite(xStatusMailbox, &status);
		
		GPIOA->BSRR = GPIO_BSRR_BR6; // TP_MOTOR (PA6) BAJO: fin de cómputo
		
		// Período exacto de 20 ms libre de deriva
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
	}
}

/* ================= TAREA 2: COMANDO REMOTO Y TELEMETRÍA UART (PRIO 2 - MEDIA) ================= */
static void UART_PrintStatus(const MotorStatus_t *st) {
	UART1_SendString("[EST] ");
	if (!st->en_marcha)         UART1_SendString("STOP");
	else if (st->modo_pasos)    UART1_SendString("PASOS");
	else                        UART1_SendString("RUN");
	
	UART1_SendString(" | REAL:");
	UART1_SendUInt(st->porcentaje_actual);
	UART1_SendString("% | SET:");
	UART1_SendUInt(st->porcentaje_set);
	UART1_SendString("%");
	if (st->modo_pasos) {
		UART1_SendString(" | REST:");
		UART1_SendUInt(st->pasos_restantes);
	}
	UART1_SendString("\r\n");
}

void vTaskUART(void *pvParameters) {
	char linea[UART_RX_BUF_SIZE];
	MotorStatus_t st = { 0, 50, 0, 0, 0 };
	uint8_t lote_activo = 0;
	
	vTaskDelay(pdMS_TO_TICKS(100));
	UART1_SendString("\r\n=== BOMBA PERISTALTICA STM32 + FreeRTOS ===\r\n");
	UART1_SendString("Comandos: RUN | STOP | SET <0-100> | PASOS <N> | EST | HELP\r\n");
	
	for (;;) {
		// Timeout de 250 ms solo para detectar rápido el fin de un lote de PASOS
		if (xSemaphoreTake(xUART_RxSemaphore, pdMS_TO_TICKS(250)) == pdPASS) {
			uint8_t i = 0;
			while (i < (UART_RX_BUF_SIZE - 1) && uart_rx_buf[i] != '\0') {
				char c = uart_rx_buf[i];
				if (c >= 'a' && c <= 'z') c -= 32;
				linea[i++] = c;
			}
			linea[i] = '\0';
			uart_line_ready = 0;
			
			xQueuePeek(xStatusMailbox, &st, 0);
			MotorCommand_t cmd = { CMD_STOP, 0, 0 };
			
			if (Str_StartsWith(linea, "RUN")) {
				cmd.tipo = CMD_RUN_CONT;
				cmd.porcentaje = st.porcentaje_set;
				lote_activo = 0;
				xQueueSend(xMotorQueue, &cmd, 0);
				UART1_SendString("OK -> RUN continuo\r\n");
				
				// Esperar 1 ciclo de vTaskMotorControl (20 ms) para leer el estado ya actualizado
				vTaskDelay(pdMS_TO_TICKS(25));
				xQueuePeek(xStatusMailbox, &st, 0);
				UART_PrintStatus(&st);
			} else if (Str_StartsWith(linea, "STOP")) {
				cmd.tipo = CMD_STOP;
				lote_activo = 0;
				xQueueSend(xMotorQueue, &cmd, 0);
				UART1_SendString("OK -> STOP\r\n");
			} else if (Str_StartsWith(linea, "SET ")) {
				uint32_t pct = Parse_UInt(&linea[4]);
				if (pct > 100) pct = 100;
				cmd.tipo = CMD_SET_PCT;
				cmd.porcentaje = (uint8_t)pct;
				xQueueSend(xMotorQueue, &cmd, 0);
				UART1_SendString("OK -> SET ");
				UART1_SendUInt(pct);
				UART1_SendString("%\r\n");
			} else if (Str_StartsWith(linea, "PASOS ") || Str_StartsWith(linea, "P ")) {
				const char *arg = (linea[1] == ' ') ? &linea[2] : &linea[6];
				uint32_t pasos = Parse_UInt(arg);
				if (pasos > 0) {
					cmd.tipo = CMD_RUN_PASOS;
					cmd.porcentaje = st.porcentaje_set;
					cmd.pasos_objetivo = pasos;
					lote_activo = 1;
					xQueueSend(xMotorQueue, &cmd, 0);
					UART1_SendString("OK -> Ejecutando ");
					UART1_SendUInt(pasos);
					UART1_SendString(" pasos\r\n");
				} else {
					UART1_SendString("ERR -> Usar: PASOS <N> (N > 0)\r\n");
				}
			} else if (Str_StartsWith(linea, "EST")) {
				UART_PrintStatus(&st);
			} else if (Str_StartsWith(linea, "HELP") || linea[0] == '?') {
				UART1_SendString("RUN | STOP | SET <0-100> | PASOS <N> (3200=1 vuelta) | EST\r\n");
			} else {
				UART1_SendString("CMD desconocido. Escriba HELP\r\n");
			}
		} else {
			// Sin repetición periódica: solo avisa cuando finaliza un lote de PASOS
			xQueuePeek(xStatusMailbox, &st, 0);
			if (!st.en_marcha && lote_activo && !st.modo_pasos) {
				lote_activo = 0;
				UART1_SendString("[FIN] Lote de pasos completado.\r\n");
			}
		}
	}
}

/* ================= TAREA 3: HMI LOCAL BOTONES + LCD (PRIO 1 - BAJA) ================= */
void vTaskHMI(void *pvParameters) {
	LCD_Init();
	
	MotorStatus_t st = { 0, 50, 0, 0, 0 };
	uint8_t  set_pct_local   = 50;
	uint8_t  cambio_pend     = 0;
	uint8_t  refrescar       = 1;
	
	uint8_t  prev_up = 1, prev_down = 1, prev_ok = 1;
	uint8_t  last_pct = 255, last_run = 255, last_modo = 255, last_set_remoto = 50;
	uint32_t last_rest = 0xFFFFFFFFUL;
	
	for (;;) {
		xQueuePeek(xStatusMailbox, &st, 0);
		
		// Si UART cambió la consigna y el usuario no está editando con botones, sincronizar
		if (!cambio_pend && st.porcentaje_set != last_set_remoto) {
			set_pct_local   = st.porcentaje_set;
			last_set_remoto = st.porcentaje_set;
			refrescar       = 1;
		}
		
		uint8_t cur_up   = (GPIOB->IDR & GPIO_IDR_IDR11) ? 1 : 0;
		uint8_t cur_down = (GPIOB->IDR & GPIO_IDR_IDR10) ? 1 : 0;
		uint8_t cur_ok   = (GPIOB->IDR & GPIO_IDR_IDR1)  ? 1 : 0;
		
		if (!cur_up && prev_up) {
			if (set_pct_local <= 95) set_pct_local += 5;
			cambio_pend = 1;
			refrescar   = 1;
		}
		if (!cur_down && prev_down) {
			if (set_pct_local >= 5) set_pct_local -= 5;
			cambio_pend = 1;
			refrescar   = 1;
		}
		if (!cur_ok && prev_ok) {
			MotorCommand_t cmd = { CMD_STOP, 0, 0 };
			if (cambio_pend) {
				cambio_pend = 0;
				last_set_remoto = set_pct_local;
				if (set_pct_local > 0) {
					cmd.tipo = CMD_RUN_CONT;
					cmd.porcentaje = set_pct_local;
				} else {
					cmd.tipo = CMD_STOP;
				}
			} else {
				if (st.en_marcha) {
					cmd.tipo = CMD_STOP;
				} else {
					cmd.tipo = CMD_RUN_CONT;
					cmd.porcentaje = set_pct_local;
				}
			}
			xQueueSend(xMotorQueue, &cmd, 0);
			refrescar = 1;
		}
		prev_up = cur_up; prev_down = cur_down; prev_ok = cur_ok;
		
		// Refrescar pantalla si cambió estado del motor o pasos restantes
		if (st.porcentaje_actual != last_pct || st.en_marcha != last_run
			|| st.modo_pasos != last_modo || (st.modo_pasos && st.pasos_restantes != last_rest)) {
			last_pct  = st.porcentaje_actual;
			last_run  = st.en_marcha;
			last_modo = st.modo_pasos;
			last_rest = st.pasos_restantes;
			refrescar = 1;
		}
			
			if (refrescar) {
				refrescar = 0;
				char linea0[17] = "EST: STOP    0% ";
				char linea1[17] = "SET: >  0%   0mL";
				
				if (st.en_marcha) {
					if (st.modo_pasos) {
						linea0[5] = 'P'; linea0[6] = 'A'; linea0[7] = 'S'; linea0[8] = 'O';
					} else {
						linea0[5] = 'R'; linea0[6] = 'U'; linea0[7] = 'N'; linea0[8] = ' ';
					}
				}
				Format_UInt(&linea0[11], st.porcentaje_actual, 3);
				
				if (st.modo_pasos && !cambio_pend) {
					char l_pasos[17] = "REST:        0 p";
					Format_UInt(&l_pasos[6], st.pasos_restantes, 8);
					for (int i = 0; i < 17; i++) linea1[i] = l_pasos[i];
				} else {
					Format_UInt(&linea1[6], set_pct_local, 3);
					uint16_t ml_min = ((uint16_t)set_pct_local * CAUDAL_MAX_ML_MIN) / 100;
					Format_UInt(&linea1[11], ml_min, 3);
					if (cambio_pend) linea1[10] = '*';
				}
				
				GPIOA->BSRR = GPIO_BSRR_BS7; // TP_HMI (PA7) ALTO: bloque I2C expropiable
				LCD_PrintAt(0, 0, linea0);
				LCD_PrintAt(1, 0, linea1);
				GPIOA->BSRR = GPIO_BSRR_BR7; // TP_HMI (PA7) BAJO
			}
			
			vTaskDelay(pdMS_TO_TICKS(30));
	}
}

/* ================= MAIN ================= */
int main(void) {
	SystemClock_72MHz_Init();
	SystemCoreClockUpdate();
	Hardware_PCB_Init();
	
	xMotorQueue       = xQueueCreate(5, sizeof(MotorCommand_t));
	xStatusMailbox    = xQueueCreate(1, sizeof(MotorStatus_t));
	xUART_RxSemaphore = xSemaphoreCreateBinary();
	
	if (xMotorQueue != NULL && xStatusMailbox != NULL && xUART_RxSemaphore != NULL) {
		xTaskCreate(vTaskMotorControl, "Motor", 160, NULL, 3, NULL);
		xTaskCreate(vTaskUART,         "UART",  192, NULL, 2, NULL);
		xTaskCreate(vTaskHMI,          "HMI",   256, NULL, 1, NULL);
		vTaskStartScheduler();
	}
	
	while (1) {}
}
