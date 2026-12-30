/*
 * FogOtgDxe - enciende los 5 V del OTG en Redmi 10C (SMB1351, I2C 0x55, QUP0 SE2).
 * Codigo GENI I2C tomado de MakrSas/topaz-woa (TopazOtgDxe).
 * Copyright (c) 2026, Makr and topaz-woa contributors.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 * Registro CMD_CHG (0x32) bit 0 = OTG_EN, segun el driver Linux smb1351.
 */
#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/IoLib.h>
#include <Library/TimerLib.h>
#include <Library/PrintLib.h>
#include <Library/UefiLib.h>
#include <Library/UefiBootServicesTableLib.h>

#define LOG(...)   DEBUG ((DEBUG_ERROR, __VA_ARGS__))
#define SE2_BASE   0x04A88000UL
#define SE2_CBCR   0x1F3A4
#define SE2_RCG    0x1F3A8
#define SE2_VOTE   12
#define TLMM_GPIO(p) (0x00500000UL + (p) * 0x1000UL)
#define SMB_ADDR   0x55
#define SMB_CMD    0x32
#define SMB_OTG    0x01

typedef struct { UINTN Base; UINT32 CbcrOff, RcgOff, VoteBit; } TOPAZ_SE;
STATIC CONST TOPAZ_SE mSe2 = { SE2_BASE, SE2_CBCR, SE2_RCG, SE2_VOTE };

#define GCC_BASE              0x01400000UL
#define GCC_QUP_VOTE          (GCC_BASE + 0x7900C)
#define GCC_QUP_VOTE_COMMON   ((1u << 6) | (1u << 7) | (1u << 8) | (1u << 9))
#define RCG_CMD_DFSR          0x14
#define RCG_PERF_DFSR(l)      (0x1C + 4 * (l))

/* GENI SE: TOPAZ_SE1 (charger / Type-C) or TOPAZ_SE2 (touch), selected by GeniOpen */
STATIC UINTN mSeBase = SE2_BASE;
#define GENI_FORCE_DEFAULT_REG   0x20
#define GENI_OUTPUT_CTRL         0x24
#define GENI_CGC_CTRL            0x28
#define SE_GENI_STATUS           0x40
#define GENI_SER_M_CLK_CFG       0x48
#define GENI_FW_REVISION_RO      0x68
#define SE_GENI_CLK_SEL          0x7C
#define SE_GENI_BYTE_GRAN        0x254
#define SE_GENI_DMA_MODE_EN      0x258
#define SE_GENI_TX_PACKING_CFG0  0x260
#define SE_GENI_TX_PACKING_CFG1  0x264
#define SE_I2C_TX_TRANS_LEN      0x26C
#define SE_I2C_RX_TRANS_LEN      0x270
#define SE_I2C_SCL_COUNTERS      0x278
#define SE_GENI_RX_PACKING_CFG0  0x284
#define SE_GENI_RX_PACKING_CFG1  0x288
#define SE_GENI_M_CMD0           0x600
#define SE_GENI_M_CMD_CTRL_REG   0x604
#define SE_GENI_M_IRQ_STATUS     0x610
#define SE_GENI_M_IRQ_EN         0x614
#define SE_GENI_M_IRQ_CLEAR      0x618
#define SE_GENI_S_IRQ_CLEAR      0x648
#define SE_GENI_TX_FIFOn         0x700
#define SE_GENI_RX_FIFOn         0x780
#define SE_GENI_TX_FIFO_STATUS   0x800
#define SE_GENI_RX_FIFO_STATUS   0x804
#define SE_GENI_RX_WATERMARK_REG 0x810
#define SE_GENI_RX_RFR_WATERMARK_REG 0x814
#define SE_DMA_TX_IRQ_CLR        0xC44
#define SE_DMA_RX_IRQ_CLR        0xD44
#define SE_GSI_EVENT_EN          0xE18
#define SE_IRQ_EN                0xE1C
#define SE_HW_PARAM_0            0xE24

#define M_CMD_DONE_EN            (1u << 0)
#define M_CMD_CANCEL_EN          (1u << 4)
#define M_I2C_ERR_MASK           ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | \
                                  (1u << 10) | (1u << 12) | (1u << 13))
#define M_I2C_NACK               (1u << 10)


STATIC UINT32 mTxDepth = 16;
STATIC UINT32 mLastIrq;

#define SE_R(o)      MmioRead32(mSeBase + (o))
#define SE_W(o, v)   MmioWrite32(mSeBase + (o), (v))

STATIC VOID GeniCancel(VOID)
{
  UINTN i;

  SE_W(SE_GENI_M_CMD_CTRL_REG, 1u << 2);         /* cancel */
  for (i = 0; i < 1000 && (SE_R(SE_GENI_M_IRQ_STATUS) & M_CMD_CANCEL_EN) == 0; i++) {
    MicroSecondDelay(1);
  }
  if (SE_R(SE_GENI_STATUS) & 1u) {
    SE_W(SE_GENI_M_CMD_CTRL_REG, 1u << 1);       /* abort */
    MicroSecondDelay(100);
  }
  SE_W(SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
}

STATIC EFI_STATUS GeniWaitDone(VOID)
{
  UINTN i;
  UINT32 st = 0;

  for (i = 0; i < 20000; i++) {
    st = SE_R(SE_GENI_M_IRQ_STATUS);
    if (st & (M_CMD_DONE_EN | M_I2C_ERR_MASK)) {
      break;
    }
    MicroSecondDelay(1);
  }
  mLastIrq = st;
  SE_W(SE_GENI_M_IRQ_CLEAR, st);
  if (st & M_I2C_ERR_MASK) {
    GeniCancel();
    return (st & M_I2C_NACK) ? EFI_NOT_FOUND : EFI_DEVICE_ERROR;
  }
  if ((st & M_CMD_DONE_EN) == 0) {
    GeniCancel();
    return EFI_TIMEOUT;
  }
  return EFI_SUCCESS;
}

EFI_STATUS I2cWrite(UINT8 Addr, CONST UINT8 *Buf, UINT32 Len, BOOLEAN Stop)
{
  UINT32 done = 0, word, n;
  UINTN i;

  SE_W(SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W(SE_I2C_TX_TRANS_LEN, Len);
  SE_W(SE_GENI_M_CMD0, (1u << 27) | ((UINT32)Addr << 9) | (Stop ? 0 : (1u << 2)));
  while (done < Len) {
    for (i = 0; i < 20000 && (SE_R(SE_GENI_TX_FIFO_STATUS) & 0x0FFFFFFF) >= mTxDepth; i++) {
      MicroSecondDelay(1);
    }
    word = 0;
    n = MIN (4, Len - done);
    CopyMem (&word, Buf + done, n);
    SE_W(SE_GENI_TX_FIFOn, word);
    done += n;
  }
  return GeniWaitDone ();
}

EFI_STATUS I2cRead(UINT8 Addr, UINT8 *Buf, UINT32 Len)
{
  UINT32 got = 0, words, word, n;
  UINTN spins = 0;

  SE_W(SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W(SE_I2C_RX_TRANS_LEN, Len);
  SE_W(SE_GENI_M_CMD0, (2u << 27) | ((UINT32)Addr << 9));
  while (got < Len && spins < 20000) {
    if (SE_R(SE_GENI_M_IRQ_STATUS) & M_I2C_ERR_MASK) {
      break;
    }
    words = SE_R(SE_GENI_RX_FIFO_STATUS) & 0x01FFFFFF;
    if (words == 0) {
      MicroSecondDelay(1);
      spins++;
      continue;
    }
    while (words-- && got < Len) {
      word = SE_R(SE_GENI_RX_FIFOn);
      n = MIN (4, Len - got);
      CopyMem (Buf + got, &word, n);
      got += n;
    }
  }
  if (got != Len) {
    GeniWaitDone ();
    return (mLastIrq & M_I2C_NACK) ? EFI_NOT_FOUND : EFI_TIMEOUT;
  }
  return GeniWaitDone ();
}

STATIC EFI_STATUS RegRead(UINT8 Addr, UINT8 Reg, UINT8 *Val)
{
  EFI_STATUS s = I2cWrite (Addr, &Reg, 1, FALSE);
  if (EFI_ERROR (s)) {
    return s;
  }
  return I2cRead (Addr, Val, 1);
}

STATIC EFI_STATUS RegWrite(UINT8 Addr, UINT8 Reg, UINT8 Val)
{
  UINT8 b[2] = { Reg, Val };
  return I2cWrite (Addr, b, 2, TRUE);
}

STATIC VOID ClocksOn(CONST TOPAZ_SE *Se)
{
  UINT32 cbcr = 0, dfs, perf, lvl, sel = 0;
  UINTN i;

  MmioOr32 (GCC_QUP_VOTE, GCC_QUP_VOTE_COMMON | (1u << Se->VoteBit));
  for (i = 0; i < 1000; i++) {
    cbcr = MmioRead32 (GCC_BASE + Se->CbcrOff);
    if ((cbcr & (1u << 31)) == 0) {
      break;
    }
    MicroSecondDelay(1);
  }
  /* QUP RCGs run in DFS mode: pick the perf level that is XO (19.2 MHz) undivided. */
  dfs = MmioRead32 (GCC_BASE + Se->RcgOff + RCG_CMD_DFSR);
  for (lvl = 0; lvl < 8; lvl++) {
    perf = MmioRead32 (GCC_BASE + Se->RcgOff + RCG_PERF_DFSR (lvl));
    LOG ("dfs[%u]=%08x\n", lvl, perf);
    if (((perf >> 8) & 7) == 0 && ((perf >> 12) & 3) == 0 && (perf & 0x1F) <= 1) {
      sel = lvl;
      break;
    }
  }
  if (lvl == 8) {
    sel = 0;
  }
  (VOID)dfs;
  (VOID)cbcr;
  SE_W(SE_GENI_CLK_SEL, sel);
  LOG ("vote=%08x cbcr=%08x cmd_dfsr=%08x clk_sel=%u\n",
          MmioRead32 (GCC_QUP_VOTE), cbcr, dfs, sel);
}

STATIC EFI_STATUS GeniInit(VOID)
{
  UINT32 fw = SE_R(GENI_FW_REVISION_RO), cfg0, cfg1, cfg[4] = { 0 }, i, idx = 7;

  mTxDepth = (SE_R(SE_HW_PARAM_0) >> 16) & 0x3F;
  LOG ("se %08x fw_rev=%08x proto=%u tx_depth=%u status=%08x\n",
          (UINT32)mSeBase, fw, (fw >> 8) & 0xFF, mTxDepth, SE_R(SE_GENI_STATUS));
  if (((fw >> 8) & 0xFF) != 3) {
    return EFI_UNSUPPORTED;
  }
  if (mTxDepth == 0) {
    mTxDepth = 16;
  }

  SE_W(SE_GSI_EVENT_EN, 0);
  SE_W(SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W(SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFF);
  SE_W(SE_DMA_TX_IRQ_CLR, 0xFFFFFFFF);
  SE_W(SE_DMA_RX_IRQ_CLR, 0xFFFFFFFF);
  SE_W(GENI_CGC_CTRL, SE_R(GENI_CGC_CTRL) | 0x7F);
  SE_W(GENI_OUTPUT_CTRL, 0x7F);
  SE_W(GENI_FORCE_DEFAULT_REG, 1);
  SE_W(SE_IRQ_EN, SE_R(SE_IRQ_EN) | (1u << 2) | (1u << 3));
  SE_W(SE_GENI_DMA_MODE_EN, SE_R(SE_GENI_DMA_MODE_EN) & ~1u);
  SE_W(SE_GENI_RX_WATERMARK_REG, mTxDepth - 1);
  SE_W(SE_GENI_RX_RFR_WATERMARK_REG, mTxDepth);
  SE_W(SE_GENI_M_IRQ_EN, SE_R(SE_GENI_M_IRQ_EN) | M_CMD_DONE_EN | M_I2C_ERR_MASK |
       (1u << 26) | (1u << 27));

  /* geni_se_config_packing(8 bpw, 4 words, msb_to_lsb) */
  for (i = 0; i < 4; i++) {
    cfg[i] = (idx << 5) | (1u << 4) | (7u << 1);
    idx = (i + 1) * 8 + 7;
  }
  cfg[3] |= 1u;
  cfg0 = cfg[0] | (cfg[1] << 10);
  cfg1 = cfg[2] | (cfg[3] << 10);
  SE_W(SE_GENI_TX_PACKING_CFG0, cfg0);
  SE_W(SE_GENI_TX_PACKING_CFG1, cfg1);
  SE_W(SE_GENI_RX_PACKING_CFG0, cfg0);
  SE_W(SE_GENI_RX_PACKING_CFG1, cfg1);
  SE_W(SE_GENI_BYTE_GRAN, 0);

  /* 100 kHz from 19.2 MHz: {div 7, t_high 10, t_low 11, t_cycle 26}; slow and safe */
  SE_W(GENI_SER_M_CLK_CFG, (7u << 4) | 1u);
  SE_W(SE_I2C_SCL_COUNTERS, (10u << 20) | (11u << 10) | 26u);
  return EFI_SUCCESS;
}

STATIC VOID EFIAPI OnReadyToBoot (IN EFI_EVENT Event, IN VOID *Context)
{
  EFI_STATUS s;
  UINT8      Before = 0, After = 0;
  UINTN      i;

  gBS->CloseEvent (Event);
  for (i = 10; i > 0; i--) {
    Print (L"FogOtg: DESCONECTA LA PC Y CONECTA EL HUB (%u s)  \r\n", (UINT32)i);
    gBS->Stall (1000 * 1000);
  }

  MmioWrite32 (TLMM_GPIO (6), 1u << 2);
  MmioWrite32 (TLMM_GPIO (7), 1u << 2);
  ClocksOn (&mSe2);
  s = GeniInit ();
  if (!EFI_ERROR (s)) {
    s = RegRead (SMB_ADDR, SMB_CMD, &Before);
  }
  if (!EFI_ERROR (s)) {
    s = RegWrite (SMB_ADDR, SMB_CMD, Before | SMB_OTG);
  }
  if (!EFI_ERROR (s)) {
    s = RegRead (SMB_ADDR, SMB_CMD, &After);
  }
  Print (L"FogOtg: %r  reg32 antes=%02x despues=%02x\r\n", s, Before, After);
  gBS->Stall (5 * 1000 * 1000);
}

EFI_STATUS EFIAPI FogOtgEntry (IN EFI_HANDLE ImageHandle, IN EFI_SYSTEM_TABLE *SystemTable)
{
  EFI_EVENT Event;

  return EfiCreateEventReadyToBootEx (TPL_CALLBACK, OnReadyToBoot, NULL, &Event);
}
