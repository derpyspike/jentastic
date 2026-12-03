#pragma once
#if RADIOLIB_EXCLUDE_LR2021 != 1
#include "RadioLibInterface.h"
#include "LR20x0Band.h"

// After TX_DONE the LR2021 waits in standby for the radio thread to restart RX, which a main-loop hold can stretch. With the
// readout task, the TX_DONE interrupt has the task restart it instead.
//
// Restarting RX after a frame is a standby and the whole RX setup again, deaf throughout, where a continuous RX is still
// listening. We keep that RX running instead, checking the chip is still in RX first.

#ifndef RADIOLIB_LR2021_MAX_PACKET_LENGTH
#define RADIOLIB_LR2021_MAX_PACKET_LENGTH 255
#endif

/**
 * \brief Adapter for LR20x0 radio family. Implements common logic for child classes.
 * \tparam T RadioLib module type for LR20x0, e.g. LR2021.
 */
template <class T> class LR20x0Interface : public RadioLibInterface
{
  public:
    LR20x0Interface(LockingArduinoHal *hal, RADIOLIB_PIN_TYPE cs, RADIOLIB_PIN_TYPE irq, RADIOLIB_PIN_TYPE rst,
                    RADIOLIB_PIN_TYPE busy);

    /// Initialise the Driver transport hardware and software.
    /// Make sure the Driver is properly configured before calling init().
    /// \return true if initialisation succeeded.
    virtual bool init() override;

    /// Apply any radio provisioning changes
    /// Make sure the Driver is properly configured before calling init().
    /// \return true if initialisation succeeded.
    virtual bool reconfigure() override;

    // Nexus SETFSK/SETFLRC (Phase 2): GFSK + FLRC programming for LR2021 (X1, sub-GHz FLRC).
    int16_t programAltModemFSK();
    int16_t programAltModemFLRC();
    uint8_t altModemCaps() const override { return 0x03; } // FSK + FLRC
    float altSensitivityDbm();

    /// Prepare hardware for sleep.  Call this _only_ for deep sleep, not needed for light sleep.
    virtual bool sleep() override;

    bool isIRQPending() override { return lora.getIrqFlags() != 0; }

#ifdef LR20X0_AGC_RESET
    bool resetAGC() override;
#endif

    /** Nexus LCS: busy pin + software RX view (LRxxxx::getStatus is protected, Stat1 mode bits unconfirmed). */
    uint8_t readChipState() override;

  protected:
    /**
     * Specific module instance
     */
    T lora;

    int16_t getCurrentRSSI() override;

    /**
     * Glue functions called from ISR land
     */
    virtual void clearRadioIsr() override;

    /**
     * Enable a particular ISR callback glue function
     */
    virtual void setRadioIsr(void (*callback)()) override { lora.setIrqAction(callback); }

    /** can we detect a LoRa preamble on the current channel? */
    virtual bool isChannelActive() override;

    /** are we actively receiving a packet (only called during receiving state) */
    virtual bool isActivelyReceiving() override;

    /**
     * Start waiting to receive a message
     */
    virtual void startReceive() override;

    /**
     *  We override to turn on transmitter power as needed.
     */
    virtual void configHardwareForSend() override;

    /**
     * Add SNR data to received messages
     */
    virtual void addReceiveMetadata(meshtastic_MeshPacket *mp) override;

    virtual void setStandby() override;

    virtual int16_t setOutputPowerLive(int8_t powerDb) override;
    virtual int16_t setSpreadingFactorLive(uint8_t targetSf, int8_t targetPwr = 0x7F) override;
    virtual uint8_t getLastRxSF() override;
    virtual uint8_t sfForRxDetector(uint8_t detector) override;
    virtual uint8_t lastRxDetectorIndex() const override { return lastRxDetector; }
    virtual float getLastRxFrequencyError() override;
    float readFrequencyError() override { return getLastRxFrequencyError(); }
    virtual uint8_t getLastRxCodingRate() override;
    virtual int16_t setSyncWordLive(uint8_t syncword) override;
    int16_t setConvolutionalCodingRate(uint8_t raw) override;
    uint8_t getConvolutionalCodingRate() const override { return convolutionalCr; }
    virtual uint8_t getSyncWord() const override;
    virtual uint8_t readRxTierProtocol() override;
    virtual bool readRxDetector(uint8_t &detector) override;

    /// Main-detector syncword: the multi-SF main tier when enabled, else the
    /// normal Meshtastic/operator syncword.
    uint8_t effectiveMainSyncword() const;

    uint8_t getLastRxDetector() const { return lastRxDetector; }

  protected:
    uint8_t lastRxDetector = 0;

    /// /nexus CONVOLUTIONAL: raw coding rate 8 or 9 for every LoRa TX, 0 = the configured long-interleaved rate
    uint8_t convolutionalCr = 0;

    /// Put convolutionalCr into RadioLib's coding rate and resend SetLoraModulationParams. Every later RadioLib
    /// modulation setter reuses it; only setCodingRate() and begin() replace it, so call this after either.
    void applyConvolutionalCodingRate();


    // GetLoraPacketStatus's coding rate accumulates the bitwise OR of every received header's rate since reset,
    // so one frame at another rate corrupts it for the session - it even reports values DS Table 9-4 does not define.
    // The frame was already decoded on its own header's rate, so time received frames on the configured one.
    uint32_t getPacketTime(uint32_t pl, bool received) override
    {
        return usesFragments() ? flrcPacketTimeMsec(pl) : computePacketTime(lora, pl, received, false);
    }

    // LR2021 works in both bands. 4 sub-GHz is Table 6-19's row we use; 8 on 2.4 GHz matches SX1280,
    // the other part sharing that band, so one mesh keeps one CW slot.
    uint8_t getCadSymbolCountSubGhz() const override { return 4; }
    uint8_t getCadSymbolCountWideLora() const override { return 8; }

    /** Empty the TX FIFO of anything an earlier TX left behind, then hand the packet to RadioLib */
    int16_t launchTransmit(size_t numbytes) override;

    /** Empty the RX FIFO of a frame nothing read out: RadioLib empties it only at the end of readData() */
    void discardUnreadRxFrame() override;

    // FLRC frames carry at most 127 bytes, so FLRC packets get a 1-byte fragment header and are split when needed.
    int16_t startTransmitFrame(size_t numbytes) override;
    uint32_t nextFrameDelayMsec() override;
    bool sendNextFrame() override;
    int readFrame(size_t &length) override;
    /** DC-DC regulator after every begin(), LDO if the variant defines LR2021_REGULATOR_LDO. Warn-only. */
    void applyRegulator();

  private:
    static const uint8_t FLRC_MAX_FRAME = 127;
    // The receiver reads each fragment from its main loop before the next one overwrites the chip's buffer
    static const uint8_t FRAG_GAP_MSEC = 10;

    uint8_t frameBuf[FLRC_MAX_FRAME];
    size_t txFragLen = 0;
    uint8_t txFragCount = 0, txFragNext = 0, txFragTag = 0;
    uint8_t rxFrag[sizeof(RadioBuffer)];
    size_t rxFragLen = 0;
    uint8_t rxFragTag = 0, rxFragCount = 0, rxFragNext = 0xFF;

    static bool usesFragments() { return meshtastic::nexusModule && meshtastic::nexusModule->altModem.mode == 2; }
    static size_t maxFrameLen() { return usesFragments() ? FLRC_MAX_FRAME : RADIOLIB_LR2021_MAX_PACKET_LENGTH; }
    static uint8_t fragmentCount(size_t len) { return (len + FLRC_MAX_FRAME - 2) / (FLRC_MAX_FRAME - 1); }
    int16_t transmitFragment();
    uint32_t flrcPacketTimeMsec(uint32_t pl);
    static constexpr uint16_t FLRC_MIN_PREAMBLE_BITS = 32;

    /** The chip's TX FIFO fill level in bytes; false on SPI failure */
    bool readTxFifoLevel(uint16_t &level);

    /** All 9 data bytes of GetLoraPacketStatus (RadioLib reads 6, without freq_offset); false on SPI failure */
    bool readLoRaPacketStatus(uint8_t (&status)[LR2021_LORA_PACKET_STATUS_LEN]);

    /** Chip-side re-init shared by the band-hop and recovery paths: front-end GPIOs, begin(), CRC, RF switch, RX gain */
    bool fullBegin(float freq);

    /** Board LF PA table after begin(); HF keeps RadioLib default. Warn-only on setOutputPower miss. */
    void applyCustomLfPaTable(float freq);

    /** Point RadioLib at the board LF PA table inside 500-1000 MHz, back at its default outside it. */
    void selectLfPaTable(float freq);

    /** setStandby()'s body, returning the standby error instead of asserting - for callers that can recover */
    int16_t trySetStandby();

    /** Restore the RX-side preamble / RNode persona / alt-modem framing before an RX arm. */
    void applyReceiveConfig();

#ifdef MESHTASTIC_RX_READOUT_TASK
    bool rearmReceiveFromIsr() override;
    void rearmReceiveFromTask() override;
    bool adoptReceiveArmedFromIsr() override;
    enum RearmState : uint8_t { REARM_NONE, REARM_PENDING, REARM_ARMED, REARM_FAILED };
    volatile uint8_t rearmState = REARM_NONE;
    volatile int16_t rearmErr = 0;
#endif

    /** The chip's mode (stat2 bits 2..0, as the LR20X0_CHIP_MODE_* below), waiting out a passing FS; 0xFF on SPI failure */
    uint8_t readChipMode();
    static constexpr uint8_t LR20X0_CHIP_MODE_STBY_RC = 1;
    static constexpr uint8_t LR20X0_CHIP_MODE_STBY_XOSC = 2;
    static constexpr uint8_t LR20X0_CHIP_MODE_FS = 3;
    static constexpr uint8_t LR20X0_CHIP_MODE_RX = 4;
    static constexpr uint8_t LR20X0_CHIP_MODE_TX = 5;

    bool readRxWatchdogChipMode(uint8_t &mode, bool &inRx) override
    {
        mode = readChipMode();
        inRx = mode == LR20X0_CHIP_MODE_RX;
        return true;
    }

    /** RX was armed continuous and nothing has put the chip into standby since */
    bool rxArmedContinuous = false;
    bool resumeRunningReceive() override;

    /** Recover a chip that lost its runtime state via the same full begin() the band-hop path uses */
    bool recoverChipStateLoss() override
    {
        if (!fullBegin(getFreq()))
            return false;
        if (meshtastic::nexusModule && meshtastic::nexusModule->altModem.mode != 0) {
            int16_t err = (meshtastic::nexusModule->altModem.mode == 1) ? programAltModemFSK()
                                                                        : programAltModemFLRC();
            return err == RADIOLIB_ERR_NONE;
        }
        return true;
    }
};
#endif
