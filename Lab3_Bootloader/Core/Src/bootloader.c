/* ECGR 4101/5101 Lab 3: USB CDC firmware updater for STM32L496ZG. */
#include "bootloader.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "stm32l4xx_hal_flash.h"
#include "stm32l4xx_hal_flash_ex.h"
#include <stdint.h>
#include <string.h>

#define APP_BASE       0x08010000UL
#define APP_END        0x08100000UL /* exclusive */
#define APP_CAPACITY   (APP_END - APP_BASE)
#define CHUNK_SIZE     64U
#define RX_SIZE        512U
#define RX_MASK        (RX_SIZE - 1U)
#define RX_TIMEOUT_MS  15000U

extern USBD_HandleTypeDef hUsbDeviceFS;

/* Single-producer/single-consumer ring: USB IRQ writes, main loop reads. */
static uint8_t rx_ring[RX_SIZE];
static volatile uint32_t rx_head, rx_tail, rx_overflow;

/* Called only from CDC_Receive_FS in USB interrupt context. */
void Bootloader_Receive(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; ++i) {
        uint32_t head = rx_head;
        uint32_t next = (head + 1U) & RX_MASK;
        if (next == rx_tail) { rx_overflow = 1U; break; }
        rx_ring[head] = buf[i];
        __DMB();
        rx_head = next;
    }
}

static int rx_get(uint8_t *value)
{
    uint32_t tail = rx_tail;
    if (tail == rx_head) return 0;
    __DMB();
    *value = rx_ring[tail];
    __DMB();
    rx_tail = (tail + 1U) & RX_MASK;
    return 1;
}

static void rx_clear(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    rx_tail = rx_head;
    rx_overflow = 0U;
    __set_PRIMASK(mask);
}

/* Strings have static storage duration: CDC may transmit asynchronously. */
static int reply(const char *text)
{
    uint32_t start = HAL_GetTick();
    do {
        uint8_t status = USBD_FAIL;
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != NULL)
            status = CDC_Transmit_FS((uint8_t *)text, (uint16_t)strlen(text));
        __set_PRIMASK(mask);
        if (status == USBD_OK) return 1;
        HAL_Delay(1);
    } while ((uint32_t)(HAL_GetTick() - start) < 1000U);
    return 0;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int vectors_valid(uint32_t sp, uint32_t reset, uint32_t limit)
{
    /* Match the application's SRAM1 and SRAM2 linker regions.
       Initial stack may point one byte past the last SRAM address. */
    int ram = (sp > 0x20000000UL && sp <= 0x20040000UL) ||
              (sp > 0x10000000UL && sp <= 0x10010000UL);
    uint32_t pc = reset & ~1UL;
    return ram && !(sp & 7U) && (reset & 1U) &&
           pc >= APP_BASE + 8U && pc < limit;
}

static int app_valid(void)
{
    return vectors_valid(*(volatile uint32_t *)APP_BASE,
                         *(volatile uint32_t *)(APP_BASE + 4U), APP_END);
}

static int layout_ok(void)
{
    /* Refuse to erase if geometry differs from the lab's assumptions. */
    /* RM0351: 1 MiB devices have two banks of 256 x 2 KiB pages.
       DUALBANK option bit controls 256/512 KiB variants, not this part. */
    if (*(volatile const uint16_t *)FLASH_SIZE_DATA_REGISTER != 1024U) return 0;
    if (FLASH_PAGE_SIZE != 2048U) return 0;
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    if (SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE) return 0;
    return 1;
}

/* The HAL takes a bank number and a bank-local page index. */
static int erase_application(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0xFFFFFFFFU;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = 32U;
    erase.NbPages = 224U; /* bank 1 pages 32..255 */
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) return 0;
    erase.Banks = FLASH_BANK_2;
    erase.Page = 0U;
    erase.NbPages = 256U; /* bank 2 pages 0..255 */
    return HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK;
}

static int program_word(uint32_t address, const uint8_t data[8])
{
    if (address < APP_BASE || address > APP_END - 8U || (address & 7U))
        return 0;
    uint64_t word = (uint64_t)le32(data) | ((uint64_t)le32(data + 4) << 32);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address, word) != HAL_OK)
        return 0;
    return *(volatile uint32_t *)address == le32(data) &&
           *(volatile uint32_t *)(address + 4U) == le32(data + 4);
}

/* No compiler-generated stack accesses after changing MSP. GNU ARM syntax. */
__attribute__((naked, noreturn)) static void jump_to_reset(uint32_t sp, uint32_t pc)
{
    __asm volatile (
        "movs r2, #0\n"
        "msr control, r2\n"
        "msr basepri, r2\n"
        "msr faultmask, r2\n"
        "msr psp, r2\n"
        "msr msp, r0\n"
        "dsb\n"
        "isb\n"
        "cpsie i\n"
        "bx r1\n"
    );
}

static void launch_application(void)
{
    uint32_t sp = *(volatile uint32_t *)APP_BASE;
    uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4U);
    if (!layout_ok() || !vectors_valid(sp, pc, APP_END)) return;
    (void)HAL_FLASH_Lock();
    (void)USBD_DeInit(&hUsbDeviceFS);
    /* HAL clock reset uses the tick, so do this before disabling IRQs. */
    if (HAL_RCC_DeInit() != HAL_OK) Error_Handler();
    /* Do not reset the board GPIO banks: preserve board power-control pins. */
    __disable_irq();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL = 0U;
    for (uint32_t i = 0; i < (sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0])); ++i) {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    SCB->VTOR = APP_BASE;
    __DSB();
    __ISB();
    jump_to_reset(sp, pc);
}

/* Transfer state. First vector double-word is withheld until completion. */
static uint8_t header[8], header_used;
static uint8_t first_word[8], word_buf[8], word_used;
static uint32_t image_len, received, write_addr, last_rx;
static uint8_t updating, failed_update;

static void abort_update(const char *message)
{
    (void)HAL_FLASH_Lock();
    if (updating) failed_update = 1U;
    updating = 0U;
    header_used = 0U;
    word_used = 0U;
    rx_clear();
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    (void)reply(message);
}

static void begin_update(void)
{
    uint32_t len = le32(header + 4);
    header_used = 0U;
    if (memcmp(header, "FWUP", 4) || len < 8U || len > APP_CAPACITY) {
        abort_update("ERR HEADER\n"); return;
    }
    if (!layout_ok()) { abort_update("ERR LAYOUT\n"); return; }
    if (HAL_FLASH_Unlock() != HAL_OK) {
        abort_update("ERR UNLOCK\n"); return;
    }
    updating = 1U;
    failed_update = 1U;
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    if (!erase_application()) { abort_update("ERR ERASE\n"); return; }
    image_len = len;
    received = 0U;
    word_used = 0U;
    write_addr = APP_BASE + 8U;
    if (!reply("READY\n")) { abort_update("ERR USB\n"); return; }
    last_rx = HAL_GetTick();
}

static void finish_update(void)
{
    if (word_used) {
        memset(word_buf + word_used, 0xFF, 8U - word_used);
        if (!program_word(write_addr, word_buf)) {
            abort_update("ERR WRITE\n"); return;
        }
    }
    if (!vectors_valid(le32(first_word), le32(first_word + 4), APP_BASE + image_len)) {
        abort_update("ERR VECTOR\n"); return;
    }
    if (rx_overflow) { abort_update("ERR OVERFLOW\n"); return; }
    if (!program_word(APP_BASE, first_word)) {
        abort_update("ERR VECTOR WRITE\n"); return;
    }
    if (HAL_FLASH_Lock() != HAL_OK) { abort_update("ERR LOCK\n"); return; }
    updating = 0U;
    failed_update = 0U;
    word_used = 0U;
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    (void)reply("DONE\n"); /* user button, not automatic launch */
}

static void receive_byte(uint8_t b)
{
    last_rx = HAL_GetTick();
    if (!updating) {
        header[header_used++] = b;
        if (header_used == sizeof(header)) begin_update();
        return;
    }
    if (received < 8U) {
        first_word[received] = b;
        if (received == 7U && !vectors_valid(le32(first_word), le32(first_word + 4), APP_BASE + image_len)) {
            abort_update("ERR VECTOR\n"); return;
        }
    } else {
        word_buf[word_used++] = b;
        if (word_used == 8U) {
            if (!program_word(write_addr, word_buf)) {
                abort_update("ERR WRITE\n"); return;
            }
            write_addr += 8U;
            word_used = 0U;
        }
    }
    ++received;
    if (received == image_len) {
        finish_update();
    } else if ((received % CHUNK_SIZE) == 0U) {
        if (!reply("ACK\n")) { abort_update("ERR USB\n"); return; }
        last_rx = HAL_GetTick();
    }
}

void Bootloader_Init(void)
{
    /* MX_GPIO_Init configures B1 (PC13) as a polled input. */
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
}

void Bootloader_Poll(void)
{
    static uint32_t button_time;
    static uint8_t button_raw, button_stable;
    uint8_t b;
    if (rx_overflow) abort_update("ERR OVERFLOW\n");
    while (rx_get(&b)) {
        receive_byte(b);
        if (rx_overflow) { abort_update("ERR OVERFLOW\n"); break; }
    }
    uint32_t now = HAL_GetTick();
    if ((updating || header_used) && (uint32_t)(now - last_rx) >= RX_TIMEOUT_MS)
        abort_update("ERR TIMEOUT\n");

    uint8_t raw = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET;
    if (raw != button_raw) { button_raw = raw; button_time = now; }
    if (raw != button_stable && (uint32_t)(now - button_time) >= 30U) {
        button_stable = raw;
        if (raw && !updating && !header_used && !failed_update && app_valid())
            launch_application();
    }
}
