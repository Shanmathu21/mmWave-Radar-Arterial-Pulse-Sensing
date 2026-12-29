/**
 * @file    bgt60.c
 * @brief   BGT60TR13C low-level driver: register access, configuration, run control and DMA FIFO burst read.
 *
 * SPI (datasheet v2.4.9 §5.3.1 Fig. 44): CS_N active low; the master drives DI and the slave captures it on the CLK
 * rising edge; the master samples DO on the rising edge -> SPI mode 0 (CPOL = 0, CPHA = 0), MSB first, up to
 * 50 MHz. SFCTL.MISO_HS_RD (reset value 1, Table 27) makes DO change on the rising edge, for timing budgets above
 * 25 MHz.
 *
 * Word format (§5.6, xensiv_bgt60trxx_set_reg / get_reg): 32 bits = ADDR[31:25] | RW[24] | DATA[23:0]; during the
 * first 8 bits the chip shifts out GSR0, then the 24-bit register content.
 */
#include "bgt60.h"
#include "board.h"

bgt60_t g_bgt60;
static SPI_HandleTypeDef hspi;
static DMA_HandleTypeDef hdma_rx, hdma_tx;
static volatile int dma_state; /**< 0 idle, 1 busy, 2 done, -1 error */
static bgt60_dma_done_cb_t dma_done_cb;

/** Drive the radar chip select (1 = high = inactive). */
static inline void cs(int level)
{
    HAL_GPIO_WritePin(RADAR_CS_PORT, RADAR_CS_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bgt60_port_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    /* Idle levels before enabling the outputs: CS high, RST high (not in reset), OE high (shifters off) */
    HAL_GPIO_WritePin(RADAR_CS_PORT, RADAR_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RADAR_RST_PORT, RADAR_RST_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RADAR_OE_PORT, RADAR_OE_PIN, GPIO_PIN_SET);

    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = RADAR_CS_PIN;
    HAL_GPIO_Init(RADAR_CS_PORT, &g);
    g.Pin = RADAR_RST_PIN | RADAR_OE_PIN;
    HAL_GPIO_Init(GPIOB, &g);

    g.Mode = GPIO_MODE_INPUT;
    g.Pin = RADAR_IRQ_PIN;
    HAL_GPIO_Init(RADAR_IRQ_PORT, &g);

    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = RADAR_SPI_AF;
    g.Pin = RADAR_SCK_PIN | RADAR_MISO_PIN | RADAR_MOSI_PIN;
    HAL_GPIO_Init(GPIOA, &g);

    hspi.Instance = RADAR_SPI;
    hspi.Init.Mode = SPI_MODE_MASTER;
    hspi.Init.Direction = SPI_DIRECTION_2LINES;
    hspi.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi.Init.NSS = SPI_NSS_SOFT;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE; /* keep SCK low between transfers */
    hspi.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    HAL_SPI_Init(&hspi);
    g_bgt60.spi_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123) / 256u;

    /* DMA1 Stream0 = SPI1_RX, Stream1 = SPI1_TX (DMAMUX requests, RM0433 Table 121). The buffers must be in
       AXI SRAM / SRAM1-3 (DMA1 cannot reach DTCM); the D-cache is off, so no cache maintenance is needed. */
    __HAL_RCC_DMA1_CLK_ENABLE();
    hdma_rx.Instance = DMA1_Stream0;
    hdma_rx.Init.Request = DMA_REQUEST_SPI1_RX;
    hdma_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_rx.Init.Mode = DMA_NORMAL;
    hdma_rx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_rx);
    __HAL_LINKDMA(&hspi, hdmarx, hdma_rx);
    hdma_tx = hdma_rx;
    hdma_tx.Instance = DMA1_Stream1;
    hdma_tx.Init.Request = DMA_REQUEST_SPI1_TX;
    hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tx.Init.Priority = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_tx);
    __HAL_LINKDMA(&hspi, hdmatx, hdma_tx);
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_SetPriority(SPI1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);

    /* IRQ (PB0) rising edge -> EXTI0: FIFO filled to at least FIFO_CREF (DS §10.3) */
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = 0;
    g.Pin = RADAR_IRQ_PIN;
    HAL_GPIO_Init(RADAR_IRQ_PORT, &g);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

void bgt60_spi_irq(void)
{
    HAL_SPI_IRQHandler(&hspi);
}

void bgt60_dma_rx_irq(void)
{
    HAL_DMA_IRQHandler(&hdma_rx);
}

void bgt60_dma_tx_irq(void)
{
    HAL_DMA_IRQHandler(&hdma_tx);
}

/** HAL callback: DMA burst read finished. Releases CS and notifies the caller. */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *h)
{
    if (h != &hspi) {
        return;
    }
    cs(1);
    dma_state = 2;
    if (dma_done_cb) {
        dma_done_cb(0);
    }
}

/** HAL callback: SPI or DMA error. Releases CS and notifies the caller. */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *h)
{
    if (h != &hspi) {
        return;
    }
    cs(1);
    dma_state = -1;
    if (dma_done_cb) {
        dma_done_cb(-1);
    }
}

int bgt60_fifo_read_dma(const uint8_t *tx, uint8_t *rx, uint32_t nbytes, bgt60_dma_done_cb_t cb)
{
    /* tx = 32-bit burst command (DS §5.7, xensiv get_fifo_data: 0xFF000000 | FIFO_ADDR << 17, unbounded) followed
       by don't-care bytes; rx receives GSR0 + 3 padding bytes, then the FIFO words MSB first. */
    if (dma_state == 1 || hspi.State != HAL_SPI_STATE_READY) {
        return -2; /* busy: nothing touched, try later */
    }
    dma_done_cb = cb;
    dma_state = 1;
    cs(0);
    if (HAL_SPI_TransmitReceive_DMA(&hspi, (uint8_t *)tx, rx, (uint16_t)nbytes) != HAL_OK) {
        cs(1);
        dma_state = -1;
        return -1;
    }
    return 0;
}

int bgt60_dma_busy(void)
{
    return dma_state == 1;
}

int bgt60_apply_config(const uint8_t *addrs, const uint32_t *vals, int n)
{
    /* As xensiv_bgt60trxx_config(): software reset first, then write the register list in order. */
    if (bgt60_soft_reset(BGT60_MAIN_SW_RESET)) {
        return -100;
    }
    for (int i = 0; i < n; i++) {
        if (bgt60_write(addrs[i], vals[i])) {
            return -200 - i;
        }
    }
    int bad = 0;
    for (int i = 0; i < n; i++) {
        uint32_t v;
        if (addrs[i] == BGT60_REG_MAIN) {
            continue; /* MAIN reset bits self-clear */
        }
        if (bgt60_read(addrs[i], &v) || v != (vals[i] & BGT60_DATA_MASK)) {
            bad++;
        }
    }
    return bad; /* number of read-back mismatches */
}

int bgt60_start(void)
{
    /* As xensiv_bgt60trxx_start_frame(true): read MAIN, set FRAME_START. FIFO reset first (clears FOF/FUF). */
    uint32_t v;
    if (bgt60_soft_reset(BGT60_MAIN_FIFO_RESET)) {
        return -1;
    }
    if (bgt60_read(BGT60_REG_MAIN, &v)) {
        return -1;
    }
    return bgt60_write(BGT60_REG_MAIN, v | BGT60_MAIN_FRAME_START);
}

int bgt60_stop(void)
{
    /* As xensiv_bgt60trxx_start_frame(false): FSM reset stops chirping (PA off) and returns to deep sleep. */
    return bgt60_soft_reset(BGT60_MAIN_FSM_RESET);
}

void bgt60_shifters(int enable)
{
    HAL_GPIO_WritePin(RADAR_OE_PORT, RADAR_OE_PIN, enable ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

uint32_t bgt60_set_spi_prescaler(uint32_t presc_log2)
{
    static const uint32_t br[9] = {0,
                                   SPI_BAUDRATEPRESCALER_2,
                                   SPI_BAUDRATEPRESCALER_4,
                                   SPI_BAUDRATEPRESCALER_8,
                                   SPI_BAUDRATEPRESCALER_16,
                                   SPI_BAUDRATEPRESCALER_32,
                                   SPI_BAUDRATEPRESCALER_64,
                                   SPI_BAUDRATEPRESCALER_128,
                                   SPI_BAUDRATEPRESCALER_256};
    if (presc_log2 < 1u || presc_log2 > 8u) {
        return 0;
    }
    HAL_SPI_DeInit(&hspi);
    hspi.Init.BaudRatePrescaler = br[presc_log2];
    HAL_SPI_Init(&hspi);
    g_bgt60.spi_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123) >> presc_log2;
    return g_bgt60.spi_hz;
}

void bgt60_hard_reset(void)
{
    /* DS §5.9 Fig. 59: while CS_N = 1, DIO3 1 -> 0 -> 1, T_RES >= 100 ns, T_CS_ARES >= 100 ns.
       xensiv_bgt60trxx_hard_reset uses 1 ms for each phase; same here. */
    cs(1);
    HAL_GPIO_WritePin(RADAR_RST_PORT, RADAR_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(RADAR_RST_PORT, RADAR_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(RADAR_RST_PORT, RADAR_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
}

/**
 * @brief One blocking 32-bit SPI transfer (MSB first).
 * @param word      Word to send.
 * @param[out] rx   Received word (GSR0 in bits 31:24), may be NULL.
 * @return 0 on success, -1 on an SPI error.
 */
static int xfer32(uint32_t word, uint32_t *rx)
{
    uint8_t tx[4] = {(uint8_t)(word >> 24), (uint8_t)(word >> 16), (uint8_t)(word >> 8), (uint8_t)word};
    uint8_t r[4];
    cs(0);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi, tx, r, 4, 10);
    cs(1);
    g_bgt60.xfers++;
    g_bgt60.gsr0_last = r[0];
    if (rx) {
        *rx = ((uint32_t)r[0] << 24) | ((uint32_t)r[1] << 16) | ((uint32_t)r[2] << 8) | r[3];
    }
    return st == HAL_OK ? 0 : -1;
}

int bgt60_write(uint8_t addr, uint32_t data)
{
    return xfer32(((uint32_t)addr << BGT60_SPI_ADDR_POS) | BGT60_SPI_WRITE | (data & BGT60_DATA_MASK), NULL);
}

int bgt60_read(uint8_t addr, uint32_t *data)
{
    uint32_t r;
    int rc = xfer32((uint32_t)addr << BGT60_SPI_ADDR_POS, &r);
    *data = r & BGT60_DATA_MASK;
    return rc;
}

int bgt60_soft_reset(uint32_t reset_bits)
{
    /* As xensiv_bgt60trxx_soft_reset: read MAIN, OR in the reset bits, write, poll until cleared, wait 10 ms */
    uint32_t v;
    if (bgt60_read(BGT60_REG_MAIN, &v)) {
        return -1;
    }
    if (bgt60_write(BGT60_REG_MAIN, v | reset_bits)) {
        return -1;
    }
    for (int i = 0; i < 1000; i++) {
        if (bgt60_read(BGT60_REG_MAIN, &v)) {
            return -1;
        }
        if ((v & reset_bits) == 0u) {
            HAL_Delay(10);
            return 0;
        }
    }
    return -2;
}

int bgt60_irq_level(void)
{
    return HAL_GPIO_ReadPin(RADAR_IRQ_PORT, RADAR_IRQ_PIN) == GPIO_PIN_SET;
}
