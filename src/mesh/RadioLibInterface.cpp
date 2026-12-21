#include "RadioLibInterface.h"
#include "ContentionStats.h"
#include "PacketProfiler.h"
#include "modules/NexusModule.h"
#if NEXUS_ENABLE_JENCORE_SNIFFER
#include "JenCoreRepeater.h"
#include "JenCoreStore.h"
#include "JenCoreVault.h"
#if NEXUS_ENABLE_JENCORE_COMPANION
#include "JenCoreCompanion.h"
#endif
#include "NodeDB.h"
#include "Router.h"
#include "gps/RTC.h"
#endif
#if NEXUS_ENABLE_RNODE
#include "RNodeEngine.h"
#include "Router.h"
#if NEXUS_ENABLE_RNODE_TCP && HAS_WIFI
#include "RNodeTcpServer.h"
#endif
#endif
#include "MeshTypes.h"
#include "NodeDB.h"
#include "PowerMon.h"
#include "RadioTxHook.h"
#include "SPILock.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "configuration.h"
#if HAS_LORA_FEM
#include "LoRaFEMInterface.h"
#endif
#include "error.h"
#include "main.h"
#include "mesh-pb-constants.h"
#include <pb_decode.h>
#include <pb_encode.h>

#if ARCH_PORTDUINO
#include "PortduinoGlue.h"
#include "meshUtils.h"
#endif

// The chip's RSSI includes any FEM LNA gain ahead of it; refer it to the antenna so it does not step when the LNA switches
static int32_t rssiAtAntenna(int32_t chipRssi)
{
#if HAS_LORA_FEM
    return chipRssi - loraFEMInterface.getRxLnaGainDb();
#else
    return chipRssi;
#endif
}

void LockingArduinoHal::spiBeginTransaction()
{
    spiLock->lock();

    ArduinoHal::spiBeginTransaction();
}

void LockingArduinoHal::spiEndTransaction()
{
    ArduinoHal::spiEndTransaction();

    spiLock->unlock();
}

#if RADIO_SPI_BULK
void LockingArduinoHal::spiTransfer(uint8_t *out, size_t len, uint8_t *in)
{
#if defined(ARDUINO_ARCH_ESP32)
    spi->transferBytes(out, in, len);
#else
    spi->transfer(out, in, len); // on nRF52 one EasyDMA transfer, not one per byte
#endif
}
#endif

RadioLibInterface::RadioLibInterface(LockingArduinoHal *hal, RADIOLIB_PIN_TYPE cs, RADIOLIB_PIN_TYPE irq, RADIOLIB_PIN_TYPE rst,
                                     RADIOLIB_PIN_TYPE busy, PhysicalLayer *_iface)
    : NotifiedWorkerThread("RadioIf"), csPin(cs), module(hal, cs, irq, rst, busy), iface(_iface)
{
    instance = this;

#if RADIO_SPI_BULK && !ARCH_PORTDUINO
    LOG_INFO("RADIO_SPI_BULK: one SPI transfer per radio command");
#endif

#ifdef MESHTASTIC_RX_READOUT_TASK
    // Before any sequence can start, not with the task in startReceive(): the first RadioSequence to wrap that call
    // would otherwise have taken nothing (the mutex was still null), leaving it with held == false while the task it
    // creates is already live and able to read out between the rest of that sequence's RadioLib calls.
    radioSeqMutex = xSemaphoreCreateRecursiveMutex();
    if (!radioSeqMutex)
        LOG_ERROR("No radio sequence mutex, RX readout task will not start");
#endif

    // Initialize unused sample slots to a sane default; sample count controls averaging.
    for (uint8_t i = 0; i < NOISE_FLOOR_SAMPLES; i++) {
        noiseFloorSamples[i] = NOISE_FLOOR_DEFAULT;
    }

#if defined(ARCH_STM32WL) && defined(USE_SX1262)
    module.setCb_digitalWrite(stm32wl_emulate_digitalWrite);
    module.setCb_digitalRead(stm32wl_emulate_digitalRead);
#endif
}

uint32_t RadioLibInterface::tcxoStartupDelayUs()
{
#if ARCH_PORTDUINO
    // 0 is an absent key; the build default applies
    if (portduino_config.dio3_tcxo_delay_us > 0)
        return (uint32_t)portduino_config.dio3_tcxo_delay_us;
    if (portduino_config.dio3_tcxo_delay_us < 0)
        LOG_WARN("Ignore Lora.DIO3_TCXO_DELAY_US %d, use %u us", portduino_config.dio3_tcxo_delay_us,
                 (unsigned)TCXO_STARTUP_DELAY_US);
#endif
    return TCXO_STARTUP_DELAY_US;
}

#ifdef ARCH_ESP32
// ESP32 doesn't use that flag
#define YIELD_FROM_ISR(x) portYIELD_FROM_ISR()
#else
#define YIELD_FROM_ISR(x) portYIELD_FROM_ISR(x)
#endif

void INTERRUPT_ATTR RadioLibInterface::isrLevel0Common(PendingISR cause)
{
    PROF_DO(prof::isrAt = micros());
    instance->disableInterrupt();

    BaseType_t xHigherPriorityTaskWoken;
    instance->notifyFromISR(&xHigherPriorityTaskWoken, cause, true);

    /* Force a context switch if xHigherPriorityTaskWoken is now set to pdTRUE.
    The macro used to do this is dependent on the port and may be called
    portEND_SWITCHING_ISR. */
    YIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void INTERRUPT_ATTR RadioLibInterface::isrRxLevel0()
{
    // With a readout task, it takes the frame out of the radio, and the interrupt stays enabled for the next one
    if (instance->rxDoneFromIsr())
        return;
    isrLevel0Common(ISR_RX);
}

void INTERRUPT_ATTR RadioLibInterface::isrTxLevel0()
{
    // Before the notify: the handler that would otherwise re-arm RX can wait behind a main-loop hold.
    instance->rearmReceiveFromIsr();
    isrLevel0Common(ISR_TX);
}

/** Our ISR code currently needs this to find our active instance
 */
RadioLibInterface *RadioLibInterface::instance;

bool RadioLibInterface::usesPin(uint32_t pin) const
{
    const uint32_t pins[] = {csPin, module.getIrq(), module.getRst(), module.getGpio(), rfSwitchRxPin, rfSwitchTxPin};
    for (uint32_t p : pins) {
        if (p != RADIOLIB_NC && p == pin)
            return true;
    }
    return false;
}

/** At most one busyRx deferral line per this interval; the line carries the count it stands for. */
#define BUSY_RX_LOG_INTERVAL_MS 30000

/** Could we send right now (i.e. either not actively receiving or transmitting)? */
bool RadioLibInterface::canSendImmediately()
{
    // We wait _if_ we are partially though receiving a packet (rather than just merely waiting for one).
    // To do otherwise would be doubly bad because not only would we drop the packet that was on the way in,
    // we almost certainly guarantee no one outside will like the packet we are sending.
    bool busyTx = isSending(); // raw JenCore/RNode frames too: they never set sendingPacket
    // isActivelyReceiving() reads the chip over SPI. Unlocked, it can split the readout task's command and wedge BUSY for
    // RadioLib's whole BUSY timeout. The lock is recursive, so a caller already holding it re-enters.
    bool busyRx = false;
    if (isReceiving) {
        RadioSequence seq(this);
        busyRx = isActivelyReceiving();
    }

    if (busyTx || busyRx) {
        if (busyTx) {
            LOG_WARN("Can not send yet, busyTx");
        }
        // If we've been trying to send the same packet more than one minute and we haven't gotten a
        // TX IRQ from the radio, the radio is probably broken.
        if (busyTx && !Throttle::isWithinTimespanMs(lastTxStart, 60000)) {
            LOG_ERROR("Hardware Failure! busyTx >60s");
            RECORD_CRITICALERROR(meshtastic_CriticalErrorCode_TRANSMIT_FAILED);
            // reboot in 5 seconds when this condition occurs.
            rebootAtMsec = Time::skipZero(lastTxStart + 65000);
        }
        if (busyRx) {
            // Normal on a busy channel, and checked on every attempt: log the count at most once per interval
            busyRxDeferred++;
            const uint32_t nowMs = Time::getMillis();
            if (lastBusyRxLogMs == 0 || Throttle::hasElapsed(lastBusyRxLogMs, BUSY_RX_LOG_INTERVAL_MS)) {
                LOG_WARN("Can not send yet, busyRx (%u deferred in %u ms)", (unsigned)busyRxDeferred,
                         (unsigned)(lastBusyRxLogMs ? nowMs - lastBusyRxLogMs : nowMs));
                busyRxDeferred = 0;
                lastBusyRxLogMs = Time::skipZero(nowMs);
            }
        }
        return false;
    } else
        return true;
}

uint32_t RadioLibInterface::maxRxFrameMsec()
{
    // A sender's header can carry any CR up to 4/8, and a hold starts before that header can be read.
    DataRate_t dr = getDataRate();
    const uint8_t ourCR = dr.lora.codingRate;
    dr.lora.codingRate = 8;
    PacketConfig_t pc = getPacketConfig();
    pc.lora.crcEnabled = true;
    const RadioLibTime_t usec = iface->calculateTimeOnAir(modemType, dr, pc, MAX_LORA_PAYLOAD_LEN);
    if (!isRadioLibTimeError(usec))
        return (usec + 999) / 1000;
    // The fallback times the frame at our own CR, which is short of the 4/8 bound the hold is for, so scale it up.
    // The preamble does not scale with CR, so the result runs long - the safe direction for a hold.
    const uint32_t ourMsec = getPacketTime(MAX_LORA_PAYLOAD_LEN);
    const uint8_t scaleCR = (ourCR >= 5 && ourCR <= 8) ? ourCR : 8;
    return (uint32_t)(((uint64_t)ourMsec * 8 + scaleCR - 1) / scaleCR);
}

bool RadioLibInterface::preambleHoldActive()
{
    // Whatever sent the cleared preamble is off the air one max frame later.
    if (preambleHoldStart && !Throttle::isWithinTimespanMs(preambleHoldStart, maxRxFrameMsec()))
        preambleHoldStart = 0;
    return preambleHoldStart != 0;
}

void RadioLibInterface::holdOnPreamble()
{
    // During a hold a refire stays latched, so the first look after it sees an external source and holds again.
    if (preambleHoldActive())
        return;
    iface->clearIrq(1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED);
    preambleHoldStart = Time::skipZero(Time::getMillis());
    preambleHoldHeaderSeen = false; // nothing says this preamble belongs to a frame we can decode yet
    LOG_TRACE("Preamble seen, cleared, holding TX");
}

bool RadioLibInterface::preambleHoldPeekable()
{
    // A frame we could decode has shown its header by now, so what is left is noise or LoRa we cannot read. Neither is
    // worth the rest of a max-frame hold: let the pre-TX CAD listen and decide (#11933).
    return preambleHoldActive() && !preambleHoldHeaderSeen &&
           Throttle::hasElapsed(preambleHoldStart, preambleHeaderGraceMsec(sf, bw, preambleLength));
}

bool RadioLibInterface::receiveDetected(uint16_t irq, unsigned long syncWordHeaderValidFlag, unsigned long preambleDetectedFlag)
{
    if (irq & syncWordHeaderValidFlag)
        preambleHoldHeaderSeen = true; // a real frame, so the hold is no longer a bare preamble the CAD may settle

    if (preambleHoldActive())
        return true;

    if (irq & syncWordHeaderValidFlag) {
        if (!activeReceiveStart) {
            activeReceiveStart = Time::skipZero(Time::getMillis());
        } else if (!Throttle::isWithinTimespanMs(activeReceiveStart, maxRxFrameMsec())) {
            // We should have gotten an RX_DONE IRQ by now if it was really a packet, so ignore HEADER_VALID flag
            activeReceiveStart = 0;
            LOG_TRACE("Ignore false header detection");
            return false;
        }
        return true;
    }

    if (irq & preambleDetectedFlag) {
        // Looks come once per CSMA backoff, too rarely to judge a preamble by symbol-time deadline (#11933).
        // Clear it so the next look sees only a fresh one, and hold TX meanwhile; a clear never aborts RX.
        holdOnPreamble();
        return true;
    }
    return false;
}

/// Send a packet (possibly by enquing in a private fifo).  This routine will
/// later free() the packet to pool.  This routine is not allowed to stall because it is called from
/// bluetooth comms code.  If the txmit queue is empty it might return an error
ErrorCode RadioLibInterface::send(meshtastic_MeshPacket *p)
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner) {
        packetPool.release(p);
        return ERRNO_DISABLED;
    }
#endif

#ifndef DISABLE_WELCOME_UNSET

    if (config.lora.region != meshtastic_Config_LoRaConfig_RegionCode_UNSET) {
        if (disabled || !config.lora.tx_enabled) {
            LOG_WARN("send - !config.lora.tx_enabled");
            packetPool.release(p);
            return ERRNO_DISABLED;
        }

    } else {
        LOG_WARN("send - lora tx disabled: Region unset");
        packetPool.release(p);
        return ERRNO_DISABLED;
    }

#else

    if (disabled || !config.lora.tx_enabled) {
        LOG_WARN("send - !config.lora.tx_enabled");
        packetPool.release(p);
        return ERRNO_DISABLED;
    }

#endif

    if (p->to == NODENUM_BROADCAST_NO_LORA) {
        LOG_DEBUG_RADIO("Drop no-LoRa pkt");
        return ERRNO_SHOULD_RELEASE;
    }

    // Sometimes when testing it is useful to be able to never turn on the xmitter
#ifndef LORA_DISABLE_SENDING
    printPacket("enqueue for send", p);

    LOG_TRACE("txGood=%d,txRelay=%d,rxGood=%d,rxBad=%d", txGood, txRelay, rxGood, rxBad);
    const meshtastic_MeshPacket *prevFront = txQueue.getFront();
    bool dropped = false;
    ErrorCode res = txQueue.enqueue(p, &dropped) ? ERRNO_OK : ERRNO_UNKNOWN;

    if (dropped) {
        txDrop++;
    }

    if (res != ERRNO_OK) { // we weren't able to queue it, so we must drop it to prevent leaks
        packetPool.release(p);
        return res;
    }
    PROF_DO(prof::mark(p->id, prof::SLOT_TXQ));

    // set (random) transmit delay to let others reconfigure their radio,
    // to avoid collisions and implement timing-based flooding.
    // Only allow shortening a pending TX timer when the front packet changed so
    // queuing behind an existing front packet does not re-roll its contention delay.
    setTransmitDelay(txQueue.getFront() != prevFront);

    return res;
#else
    packetPool.release(p);
    return ERRNO_DISABLED;
#endif
}

meshtastic_QueueStatus RadioLibInterface::getQueueStatus()
{
    meshtastic_QueueStatus qs;

    qs.res = qs.mesh_packet_id = 0;
    qs.free = txQueue.getFree();
    qs.maxlen = txQueue.getMaxLen();

    return qs;
}

bool RadioLibInterface::canSleep(bool deepSleep)
{
    // A packet being actively transmitted has already left the TX queue (sendingPacket), so
    // check it separately. It only vetoes deep sleep: light sleep keeps the radio powered and
    // the TX finishes on its own, but deep sleep powers the radio down and would truncate the
    // packet on air.
    bool res = txQueue.empty() && !(deepSleep && isSending());
    if (!res) { // only print debug messages if we are vetoing sleep
        LOG_DEBUG_RADIO("Radio wait to sleep, txEmpty=%d, txInFlight=%d", txQueue.empty(), isSending());
    }
    return res;
}

/** Allow other firmware components to ask whether we are currently sending a packet
Initially implemented to protect T-Echo's capacitive touch button from spurious presses during tx
*/
bool RadioLibInterface::isSending()
{
    return sendingPacket != NULL || isRawSending();
}

/** Attempt to cancel a previously sent packet.  Returns true if a packet was found we could cancel */
bool RadioLibInterface::cancelSending(NodeNum from, PacketId id)
{
    auto p = txQueue.remove(from, id);
    if (p) {
        RadioTxHooks::packetReleased(this, p);
        packetPool.release(p); // free the packet we just removed
    }

    bool result = (p != NULL);
    LOG_DEBUG_RADIO("cancelSending id=0x%08x, removed=%d", id, result);
    return result;
}

/** Attempt to find a packet in the TxQueue. Returns true if the packet was found. */
bool RadioLibInterface::findInTxQueue(NodeNum from, PacketId id)
{
    return txQueue.find(from, id);
}

void RadioLibInterface::updateNoiseFloor()
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
    // Only sample from idle receive mode. TX/RX-critical paths must return to radio work quickly.
    if (!isReceiving || isSending()) {
        return;
    }
    // Ahead of the lock and the chip reads below, which then cost nothing on the iterations this skips
    if (Throttle::isWithinTimespanMs(lastNoiseFloorUpdate, NOISE_FLOOR_UPDATE_INTERVAL_MS)) {
        return;
    }

    int16_t rssi;
#if HAS_LORA_FEM
    bool lnaWindowDone = false, lnaWasOn = false;
    int16_t rssiOther = NOISE_FLOOR_INVALID;
#endif
    {
        // Three chip reads from the main loop, which holds no sequence of its own: unlocked, the readout task can land
        // between them and wedge BUSY for RadioLib's whole timeout, same as canSendImmediately() above.
        RadioSequence seq(this);
        if (isActivelyReceiving() || isIRQPending()) {
            return;
        }
        lastNoiseFloorUpdate = Time::getMillis();
        rssi = getCurrentRSSI();
#if HAS_LORA_FEM
        // Pair the reading with one on the other RX path; the lock keeps a transmit from starting while the LNA is switched
        if (loraFEMInterface.isLnaAuto()) {
            lnaWasOn = loraFEMInterface.isLnaEnabled();
            loraFEMInterface.setRxLnaPath(!lnaWasOn);
            delayMicroseconds(loraFEMInterface.getLnaSettleUs());
            rssiOther = getCurrentRSSI();
            if (isValidNoiseRssi(rssi) && isValidNoiseRssi(rssiOther)) {
                lnaWindowDone = loraFEMInterface.addLnaAutoSample(lnaWasOn ? rssi : rssiOther, lnaWasOn ? rssiOther : rssi);
            }
            loraFEMInterface.setRxLnaPath(loraFEMInterface.isLnaEnabled());
        }
#endif
    }
    if (!isValidNoiseRssi(rssi)) {
        LOG_DEBUG_RADIO("Skipping invalid RSSI reading: %d", rssi);
        return;
    }
#if HAS_LORA_FEM
    if (loraFEMInterface.isLnaAuto()) {
        LOG_DEBUG_RADIO("FEM LNA auto pair: %d dBm on, %d dBm bypassed", lnaWasOn ? rssi : rssiOther,
                        lnaWasOn ? rssiOther : rssi);
    }
    if (lnaWindowDone) {
        loraFEMInterface.saveLnaAutoDecision();
        const bool lnaOn = loraFEMInterface.isLnaEnabled();
        const float benefitDb = loraFEMInterface.getLnaAutoBenefitTenthsDb() / 10.0f;
        if (lnaOn == lnaWasOn) {
            LOG_DEBUG("FEM LNA auto: LNA buys %.1f dB, stays %s", benefitDb, lnaOn ? "in" : "bypassed");
        } else {
            LOG_INFO("FEM LNA auto: LNA buys %.1f dB, now %s", benefitDb, lnaOn ? "in" : "bypassed");
            // The window holds readings from the old path; restart it rather than average across the switch
            resetNoiseFloor();
            return;
        }
    }
#endif

    const int32_t sample = rssiAtAntenna(rssi);
    noiseFloorSamples[currentSampleIndex] = sample;
    currentSampleIndex++;

    if (currentSampleIndex >= NOISE_FLOOR_SAMPLES) {
        currentSampleIndex = 0;
        isNoiseFloorBufferFull = true;
    }

    currentNoiseFloor = getAverageNoiseFloorInternal();

    LOG_TRACE("Noise floor: %d dBm (samples: %d, latest: %d dBm)", currentNoiseFloor, getNoiseFloorSampleCountInternal(), sample);
}

uint8_t RadioLibInterface::getNoiseFloorSampleCountInternal() const
{
    return isNoiseFloorBufferFull ? NOISE_FLOOR_SAMPLES : currentSampleIndex;
}

int32_t RadioLibInterface::getAverageNoiseFloorInternal() const
{
    uint8_t sampleCount = getNoiseFloorSampleCountInternal();

    if (sampleCount == 0) {
        return NOISE_FLOOR_DEFAULT;
    }

    int32_t sum = 0;
    for (uint8_t i = 0; i < sampleCount; i++) {
        sum += noiseFloorSamples[i];
    }

    return sum / sampleCount;
}

int32_t RadioLibInterface::getAverageNoiseFloor()
{
    return getAverageNoiseFloorInternal();
}

int32_t RadioLibInterface::getNoiseFloor()
{
    return currentNoiseFloor;
}

bool RadioLibInterface::hasNoiseFloorSamples()
{
    return getNoiseFloorSampleCountInternal() > 0;
}

uint8_t RadioLibInterface::getNoiseFloorSampleCount()
{
    return getNoiseFloorSampleCountInternal();
}

void RadioLibInterface::resetNoiseFloor()
{
    currentSampleIndex = 0;
    isNoiseFloorBufferFull = false;
    currentNoiseFloor = NOISE_FLOOR_DEFAULT;
    LOG_DEBUG_RADIO("Noise floor reset - rolling window will restart");
}

bool RadioLibInterface::randomBytes(uint8_t *buffer, size_t length)
{
    if (!buffer || length == 0 || !iface) {
        return false;
    }

    // Older RadioLib versions only expose random(min, max), so fill the buffer byte-by-byte.
    for (size_t i = 0; i < length; ++i) {
        int32_t value = iface->random(0, 255);
        if (value < 0) {
            return false;
        }
        buffer[i] = static_cast<uint8_t>(value & 0xFF);
    }

    return true;
}

/** radio helper thread callback.
We never immediately transmit after any operation (either Rx or Tx). Instead we should wait a random multiple of
'slotTimes' (see definition in RadioInterface.h) taken from a contention window (CW) to lower the chance of collision.
The CW size is determined by setTransmitDelay() and depends either on the current channel utilization or SNR in case
of a flooding message. After this, we perform channel activity detection (CAD) and reset the transmit delay if it is
currently active.
*/
// In software-IRQ-poll mode (LORA_DIO1_SOFTWARE_POLL) a 1ms poll tick is almost always pending, so
// TX timers must be allowed to overwrite the pending notification or TX scheduling starves. On all
// other targets keep the historical non-overwriting behavior.
#ifdef LORA_DIO1_SOFTWARE_POLL
static constexpr bool txTimerOverwrite = true;
#else
static constexpr bool txTimerOverwrite = false;
#endif

// cppcheck-suppress constParameterPointer ; a function pointer can't meaningfully point to const
bool RadioLibInterface::isIsrTxCallback(void (*callback)())
{
    return callback == isrTxLevel0;
}

void RadioLibInterface::scheduleIrqPollTick()
{
    // Never overwrite a pending notification (especially TRANSMIT_DELAY_COMPLETED),
    // otherwise poll ticks would starve TX scheduling.
    //
    // There is a single notification slot, so while a TX is queued and the radio is busy receiving,
    // the self-rescheduling TRANSMIT_DELAY_COMPLETED timer (which does overwrite, see txTimerOverwrite)
    // can keep the slot and prevent a poll tick from being scheduled. In that window a completing
    // RX/TX is not seen by the poll; RadioInterface's pollMissedIrqs() (~1s) is the backup that
    // recovers it, so the effect is bounded added latency under heavy contention, not a lost event.
    notifyLater(1, ISR_POLL_TICK, false);
}

void RadioLibInterface::deliverPendingIrqFromPoll(PendingISR cause)
{
    disableInterrupt(); // stop polling; this is the poll-path equivalent of isrLevel0Common()
    notify(cause, true);
}

void RadioLibInterface::onNotify(uint32_t notification)
{
    // Frames the readout task captured: deliver them on any notification. The task's readData() clears RX_DONE, so the
    // ISR_RX case below cannot rely on seeing a terminal IRQ. Re-notify only when this was not already ISR_RX.
    if (deliverCapturedFrames() && isReceiving && notification != ISR_RX)
        notify(ISR_RX, false);
#ifdef PROFILE_PACKETS
    if (prof::isrAt && (notification == ISR_TX || notification == ISR_RX)) {
        prof::add(prof::ISR_LATENCY, micros() - prof::isrAt);
        if (notification == ISR_TX)
            prof::add(prof::TX_AIR, prof::isrAt - prof::txStartAt);
        prof::isrAt = 0;
    }
#endif

    switch (notification) {
    case ISR_TX: {
        if (sendingPacket) {
            if (uint32_t wait = nextFrameDelayMsec()) {
                notifyLater(wait, NEXT_FRAME, true); // sendingPacket stays set, so nothing else is sent meanwhile
                break;
            }
        }
        onTransmitDone();
        break;
    }
    case NEXT_FRAME: {
        PROF_DO(prof::txStartAt = micros());
        if (sendingPacket && sendNextFrame()) {
            enableInterrupt(isrTxLevel0);
            break;
        }
        onTransmitDone();
        break;
    }
    case ISR_RX: {
        // Set false where the radio is to be left as it is. Never an early break: the task's notify(ISR_RX) may have
        // overwritten a pending TRANSMIT_DELAY_COMPLETED - one notification slot - so skipping the setTransmitDelay()
        // below would strand a queued packet until the next send() or radio interrupt happened to re-arm its timer.
        bool rearmWanted = true;
        // Nexus SETFSK/SETFLRC: PREAMBLE_DETECTED/HEADER_VALID/SYNC are routed to the edge-triggered DIO1
        // (MESHTASTIC_RADIOLIB_IRQ_RX_FLAGS), so every packet's own preamble fires this notification BEFORE RX_DONE.
        // Handled as a completed receive it reads an empty buffer (silent rxBad) and the re-arm below puts the chip in
        // standby - aborting the packet in flight. LoRa only survives because its 32 ms preamble outlasts the ~1 ms
        // abort+re-arm; FSK's whole preamble+sync is ~0.3 ms (16 bits @ 50 kbps), so the chip never re-syncs and the
        // receiver is deaf to every packet - bench 2026-10-18: SX1262 AND SX1280 pairs both deaf, clean logs.
        // Guard: terminal events only. A preamble/header-only edge: clear the latch so DIO1 drops (RX_DONE then
        // produces a fresh edge instead of waiting for the ~1 s pollMissedIrqs backup), re-arm the interrupt, no abort.
        if (!iface->checkIrq(RADIOLIB_IRQ_RX_DONE) && !iface->checkIrq(RADIOLIB_IRQ_TIMEOUT) &&
            !iface->checkIrq(RADIOLIB_IRQ_CRC_ERR) && !iface->checkIrq(RADIOLIB_IRQ_HEADER_ERR)) {
            iface->clearIrq((1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED) | (1UL << RADIOLIB_IRQ_HEADER_VALID) |
                            (1UL << RADIOLIB_IRQ_SYNC_WORD_VALID));
            if (!sendingPacket)
                enableInterrupt(isrRxLevel0);
            rearmWanted = false;
        } else if (rxReadoutActive()) {
            // The readout task has already taken the frames out of the radio, so this makes no RadioLib calls and
            // deliberately runs outside the radio-sequence lock: it enqueues packets, and holding the lock across
            // that would delay the next readout for no reason.
            // A CAD handoff's frame among these ends its wait (handleReceiveInterrupt() clears cadHandoffRxStart).
            deliverCapturedFrames();
            if (!isReceiving) {
                rearmWanted = false; // this thread has since moved the radio on (a scan or a TX): leave it there
            } else if (cadHandoffRxStart) {
                // No frame for the handoff. Its RX is still running, unless it ended without one, which the task leaves
                // to this thread: expired empty or a damaged header, with the chip possibly in standby.
                RadioSequence seq(this);
                if (!cadHandoffRxEnded())
                    rearmWanted = false; // the handoff's own RX is still running: nothing to re-arm
                else
                    handleReceiveInterrupt(); // logs it and clears the flags; the re-arm below puts the chip back in RX
            }
        } else {
            RadioSequence seq(this);
            handleReceiveInterrupt();
        }
        if (rearmWanted) {
            // Re-arm for the next packet, as one sequence. Where the radio can tell that its RX is still running,
            // rearmReceive() picks that RX back up instead of standing by first, so a second packet that is already
            // arriving is not aborted; the others restart RX.
            RadioSequence seq(this);
            rearmReceive();
        }
        setTransmitDelay();
        break;
    }
    case ISR_POLL_TICK:
        handleSoftwareLoraIrqPoll();
        break;
    case TRANSMIT_DELAY_COMPLETED:
        if (txStageDueMs) {
            // Brought forward by scheduleTransmitDelayCompleted(): stage, then wait until the backoff really ends
            const uint32_t dueMs = txStageDueMs;
            txStageDueMs = 0;
            stageTxEarly(txQueue.getFront());
            const uint32_t now = Time::getMillis();
            if (!Throttle::deadlinePassedAt(now, dueMs)) {
                notifyLater(dueMs - now, TRANSMIT_DELAY_COMPLETED, txTimerOverwrite);
                break;
            }
        }

        // If we are not currently in receive mode, then restart the random delay (this can happen if the main thread
        // has placed the unit into standby)  FIXME, how will this work if the chipset is in sleep mode?
        if (!txQueue.empty()) {
            const bool clear = canSendImmediately();
            // An old bare preamble is noise or LoRa we cannot decode; the CAD below judges the channel instead.
            const bool peek = !clear && sendingPacket == NULL && preambleHoldPeekable();
            // Snapshotted: the scan below can age the hold out, and the log would then read the cleared stamp.
            const uint32_t peekHoldStart = peek ? preambleHoldStart : 0;
            if (!clear && !peek) {
                setTransmitDelay(); // currently Rx/Tx-ing: reset random delay
            } else {
                meshtastic_MeshPacket *txp = txQueue.getFront();
                assert(txp);
                const uint32_t now = Time::getMillis();
                // Not `long remaining = tx_after - Time::getMillis()`: that uint32_t subtraction widens to
                // ~4.29e9 where long is 64-bit (portduino), rescheduling a due packet ~49.7 days out.
                if (txp->tx_after && !Throttle::deadlinePassedAt(now, txp->tx_after)) {
                    // There's still some delay pending on this packet, so resume waiting for it to elapse
                    notifyLater(txp->tx_after - now, TRANSMIT_DELAY_COMPLETED, txTimerOverwrite);
                } else if (const RadioTxHook::PreTxAction action = RadioTxHooks::beforeTransmit(this, txp);
                           action == RadioTxHook::PRETX_DROP) {
                    // A module refuses this packet on the radio config we are holding: drop it rather
                    // than transmit it, and move on to the next queued packet.
                    meshtastic_MeshPacket *bad = txQueue.dequeue();
                    LOG_DEBUG("Drop Tx packet 0x%08x, refused before transmit", bad->id);
                    RadioTxHooks::packetReleased(this, bad);
                    packetPool.release(bad);
                    setTransmitDelay();
                } else if (action == RadioTxHook::PRETX_DEFER) {
                    setTransmitDelay(); // the radio config moved, so re-run the delay and scan on it
                } else {
                    // The scan and the transmit it decides are one sequence: a readout landing between them would
                    // clear the flags startTransmit() is about to set up, or on SX128x leave the chip in standby.
                    RadioSequence seq(this);
                    // Listen-before-talk: a CAD preamble scan immediately before we key up.
                    LOG_DEBUG_RADIO("CAD arm");
                    scanForTx = txp;
                    const bool channelActive = isChannelActive();
                    scanForTx = nullptr;
                    if (channelActive) { // currently traffic on the channel?
                        LOG_DEBUG_RADIO("CAD busy");
#if NEXUS_ENABLE_JENCORE_SNIFFER
                        meshtasticCadBusy++;
#endif
                        // Beacon target or not: reconfigureForBeaconTX() already left RX running on that
                        // config, so skipping this only ever left the node deaf in standby.
                        rearmReceive();
                        setTransmitDelay();
                    } else {
                        LOG_DEBUG_RADIO("CAD free");
                        if (peek)
                            LOG_DEBUG_RADIO("Preamble hold released, CAD clear %ums after the sighting",
                                            Time::getMillis() - peekHoldStart);
                        // Send any outgoing packets we have ready as fast as possible to keep the time between channel scan and
                        // actual transmission as short as possible
                        txp = txQueue.dequeue();
                        assert(txp);
                        startSend(txp);
                        LOG_TRACE("%d packets in TX queue", txQueue.getMaxLen() - txQueue.getFree());
                    }
                }
            }
        } else {
            // Do nothing, because the queue is empty
        }
        break;
    default:
        assert(0); // We expected to receive a valid notification from the ISR
    }
}

void RadioLibInterface::onTransmitDone()
{
    meshtastic_MeshPacket *sent;
    {
        // The detach and the re-arm are one sequence: a readout between them would clear the flags the arm
        // sets up, and the hook's pre-stage switch must not land mid-readout either. The adopt below needs it
        // too: inside it the readout task cannot be partway through the re-arm it is taking over.
        RadioSequence seq(this);
        sent = handleTransmitInterrupt(); // radio already back on the home config
        // Let the hooks pre-stage the radio for the NEXT queued packet. Not required for correctness -
        // TRANSMIT_DELAY_COMPLETED asks again before the scan, which is where the answer is acted on -
        // but it keeps the post-TX listen window on the channel we are about to transmit on.
        (void)RadioTxHooks::beforeTransmit(this, txQueue.getFront());
        if (!adoptReceiveArmedFromIsr())
            startReceive();
    }
    setTransmitDelay();
    finishSentPacket(sent); // outside the lock: it only logs airtime and prints
#if NEXUS_ENABLE_JENCORE_SNIFFER
    // A JenCore frame never follows a transmission straight away: hold it back a few random slots.
    jencoreRepeater.afterTransmit(slotTimeMsec);
#endif
#if NEXUS_ENABLE_JENCORE_SNIFFER || NEXUS_ENABLE_RNODE
    wakeJenCoreRelay();
#endif
}

void RadioLibInterface::setTransmitDelay(bool allowShorten)
{
    meshtastic_MeshPacket *p = txQueue.getFront();
    if (!p) {
        return; // noop if there's nothing in the queue
    }

    // We want all sending/receiving to be done by our daemon thread.
    // We use a delay here because this packet might have been sent in response to a packet we just received.
    // So we want to make sure the other side has had a chance to reconfigure its radio.

    if (p->tx_after) {
        uint32_t now = Time::getMillis();
        if (Throttle::deadlinePassedAt(now, p->tx_after)) {
            // The initial late rebroadcast window has elapsed; use SNR-weighted rebroadcast backoff
            // while keeping tx_after non-zero so normal packets retain queue and eviction priority.
            p->tx_after = Time::timerEndsAtMillis(getTxDelayMsecWeighted(p));
        }
        scheduleTransmitDelayCompleted(p->tx_after - now, allowShorten);
    } else if (p->rx_snr == 0 && p->rx_rssi == 0) {
        /* We assume if rx_snr = 0 and rx_rssi = 0, the packet was generated locally.
         *   This assumption is valid because of the offset generated by the radio to account for the noise
         *   floor.
         */
        startTransmitTimer(true, allowShorten);
    } else {
        // If there is a SNR, start a timer scaled based on that SNR.
        LOG_TRACE("rx_snr found. hop_limit:%d rx_snr:%f", p->hop_limit, p->rx_snr);
        startTransmitTimerRebroadcast(p, allowShorten);
    }
}

void RadioLibInterface::startTransmitTimer(bool withDelay, bool allowShorten)
{
    // If we have work to do and the timer wasn't already scheduled, schedule it now
    if (!txQueue.empty()) {
        uint32_t delay = !withDelay ? 1 : getTxDelayMsec();
        scheduleTransmitDelayCompleted(delay, allowShorten); // This will implicitly enable
    }
}

void RadioLibInterface::startTransmitTimerRebroadcast(meshtastic_MeshPacket *p, bool allowShorten)
{
    // If we have work to do and the timer wasn't already scheduled, schedule it now
    if (!txQueue.empty()) {
        uint32_t delay = getTxDelayMsecWeighted(p);
        scheduleTransmitDelayCompleted(delay, allowShorten); // This will implicitly enable
    }
}

void RadioLibInterface::scheduleTransmitDelayCompleted(uint32_t delay, bool allowShorten)
{
    // Where the driver wants it, fire at once so the radio thread writes the payload while RX runs, then wait out the
    // rest of the backoff
    txStageDueMs = 0;
    if (delay >= TX_STAGE_EARLY_MIN_MS && wantsEarlyTxStage()) {
        txStageDueMs = Time::timerEndsAtMillis(delay);
        delay = 1;
    }
    if (allowShorten) {
        notifyLaterOrShorten(delay, TRANSMIT_DELAY_COMPLETED, txTimerOverwrite);
    } else {
        notifyLater(delay, TRANSMIT_DELAY_COMPLETED, txTimerOverwrite);
    }
}

/**
 * If the packet is not already in the late rebroadcast window, move it there
 */
void RadioLibInterface::clampToLateRebroadcastWindow(NodeNum from, PacketId id)
{
    // Look for non-late packets only, so we don't do this twice!
    meshtastic_MeshPacket *p = txQueue.remove(from, id, true, false);
    if (p) {
        // Only BASEEARLY's slot is kept: TIMING ROUTER alone still lets ROUTER_LATE and LATEBASE move a packet late.
        // TIMING CLIENT makes shouldRebroadcastEarlyLikeRouter() false, so the packet was never early to begin with.
        if (baseRelaysFavoriteEarly(p) && shouldRebroadcastEarlyLikeRouter(p)) {
            // Keep the early slot, a late relay would defeat its purpose
            if (!txQueue.enqueue(p))
                packetPool.release(p);
            return;
        }
        p->tx_after = Time::timerEndsAtMillis(getTxDelayMsecWeightedWorst(p->rx_snr));
        bool dropped = false;
        if (txQueue.enqueue(p, &dropped)) {
            LOG_TRACE("Move queued packet to late rebroadcast window %ums from now", (uint32_t)(p->tx_after - millis()));
        } else {
            packetPool.release(p);
        }
        if (dropped) {
            txDrop++;
        }
    }
}

/**
 * If there is a packet pending TX in the queue with a worse hop limit, remove it pending replacement with a better version
 * @return Whether a pending packet was removed
 */
bool RadioLibInterface::removePendingTXPacket(NodeNum from, PacketId id, uint32_t hop_limit_lt)
{
    meshtastic_MeshPacket *p = txQueue.remove(from, id, true, true, hop_limit_lt);
    if (p) {
        LOG_DEBUG_RADIO("Drop pending-TX packet 0x%08x, hop limit %d", p->id, p->hop_limit);
        RadioTxHooks::packetReleased(this, p);
        packetPool.release(p);
        return true;
    }
    return false;
}

bool RadioLibInterface::sendRawFrame(const uint8_t *bytes, size_t len)
{
#if NEXUS_ENABLE_JENWAN
    // An external owner (JenWAN) has the modem programmed for LoRaWAN and is inside a join
    // or RX window. Transmitting here would collide on SPI and clobber that window. Guarded
    // at this chokepoint so every raw sender inherits it, not just the ones known today.
    if (externalRadioOwner)
        return false;
#endif
    // Must not collide with the normal packet TX path or an in-flight raw frame. Listen-before-talk
    // is the caller's job (see maybeSendJenCoreFrame), which leaves the radio in standby.
    if (len == 0 || len > sizeof(rawTxBuf) || isSending()) {
        LOG_WARN("sendRawFrame rejected (len=%u sending=%d)", (unsigned)len, isSending());
        return false;
    }
    if (disabled || !config.lora.tx_enabled) {
        LOG_WARN("sendRawFrame - tx disabled");
        return false;
    }

    memcpy(rawTxBuf, bytes, len);
    rawTxLen = len;

    // Drive the radio into TX. startTransmit() arms the TX-done IRQ which
    // handleTransmitInterrupt() will route to completeRawSend(). rawSending is set before
    // configHardwareForSend() so drivers can pick the JenCore sync word for this frame.
    rawSending = true;
    enableInterrupt(isrTxLevel0);

    rawTxSf = 0;
    rawTxSync = 0;
#if HAS_NEXUS
    if (meshtastic::nexusModule && meshtastic::nexusModule->multiSFConfig.enabled) {
        const meshtastic::nexus::MultiSFConfig &cfg = meshtastic::nexusModule->multiSFConfig;
        uint8_t wanted = meshtastic::nexus::TIER_NONE;
        if (rawSendingType == RAW_SEND_RNODE)
            wanted = meshtastic::nexus::TIER_RNODE;
        else if (rawSendingType == RAW_SEND_JENCORE)
            wanted = meshtastic::nexus::TIER_MESHCORE;
        if (wanted != meshtastic::nexus::TIER_NONE) {
            bool found = false;
            if (meshtastic::nexus::tierCarriesProtocol(cfg.main_protocol, wanted)) {
                rawTxSync = meshtastic::nexus::tierTxSyncword(cfg.main_syncword, wanted, syncWord);
                found = true;
            }
            if (!found) {
                for (uint8_t i = 0; i < cfg.side_count; ++i) {
                    if (cfg.side[i].enabled && meshtastic::nexus::tierCarriesProtocol(cfg.side[i].protocol, wanted)) {
                        rawTxSf = cfg.side[i].sf;
                        rawTxSync = meshtastic::nexus::tierTxSyncword(cfg.side[i].syncword, wanted, syncWord);
                        break;
                    }
                }
            }
        }
    }
#endif
#if NEXUS_ENABLE_RNODE || NEXUS_ENABLE_JENCORE_SNIFFER
    if (rawSendingType == RAW_SEND_RNODE || rawSendingType == RAW_SEND_JENCORE)
        rnodeRadioDirty = true;
#endif
    configHardwareForSend();
    rawTxSfUsed = rawTxSf ? rawTxSf : getSF();
    timingSf = rawTxSfUsed;
    rawTxAirtimeMs = getPacketTime(rawTxLen, false);
    timingSf = 0;
    int res = iface->startTransmit(rawTxBuf, rawTxLen);
    if (res != RADIOLIB_ERR_NONE) {
        LOG_ERROR("sendRawFrame startTransmit failed, error=%d", res);
        rawSending = false;
        rawTxLen = 0;
        startReceive();
        return false;
    }
    lastTxStart = millis();
    return true;
}

bool RadioLibInterface::jencoreTxPossible()
{
    return !disabled && config.lora.tx_enabled;
}

bool RadioLibInterface::jencoreWithinDutyCycle()
{
    // Same duty-cycle guard as Router::send: a foreign-protocol frame must not push us over the regional limit.
    const float effectiveDutyCycle = getEffectiveDutyCycle();
    return config.lora.override_duty_cycle || effectiveDutyCycle >= 100 || airTime->utilizationTXPercent() <= effectiveDutyCycle;
}

bool RadioLibInterface::jencoreTxAllowed()
{
    return jencoreTxPossible() && jencoreWithinDutyCycle();
}

bool RadioLibInterface::queueJenCoreFrame(const uint8_t *bytes, size_t len)
{
#if NEXUS_ENABLE_JENCORE_COMPANION
    if (!JenCoreRepeater::isJenCoreEnabled() || !bytes || len == 0 || len > JenCoreRepeater::MAX_FRAME_LEN)
        return false;

#if NEXUS_ENABLE_JENWAN
    // Refuse at admission while JenWAN holds the radio, rather than queueing a frame the
    // relay tick will retry on every pass for the length of the LoRaWAN window.
    if (externalRadioOwner) {
        LOG_WARN("JenCore TX refused: the radio is held by JenWAN");
        return false;
    }
#endif

    if (!jencoreTxAllowed()) {
        LOG_WARN("JenCore TX refused: tx disabled or duty cycle exceeded");
        return false;
    }

    // Our own text outranks every queued flood (it evicts the worst one when the queue is full) but never evicts
    // another frame of ours (advert, discover reply) or routed traffic.
    if (!jencoreRepeater.queueOwnFrame(bytes, len)) {
        LOG_WARN("JenCore TX refused: the relay queue holds only own and routed frames");
        return false;
    }

    jencoreCompanion.noteTransmitted(bytes, len);
    jencoreCompanion.txSent++;
    wakeJenCoreRelay();
    return true;
#else
    (void)bytes;
    (void)len;
    return false;
#endif
}

void RadioLibInterface::logAirtimeSf(reportTypes type, uint32_t ms, uint8_t sf)
{
    airTime->logAirtime(type, ms);
    sfAirtime.log(type == TX_LOG, sf, ms, airTime->getSecondsSinceBoot());
}

void RadioLibInterface::completeRawSend()
{
    rawSending = false;
    uint32_t xmitMsec = rawTxAirtimeMs ? rawTxAirtimeMs : getPacketTime(rawTxLen, false);
    rawTxAirtimeMs = 0;
    logAirtimeSf(TX_LOG, xmitMsec, rawTxSfUsed);
#if NEXUS_ENABLE_JENCORE_SNIFFER
    if (rawSendingType == RAW_SEND_JENCORE) {
        jencoreRepeater.txAirtimeMs += xmitMsec;
    }
#endif
#if NEXUS_ENABLE_RNODE
    if (rawSendingType == RAW_SEND_RNODE) {
        rnodeEngine.txPackets++;
        rnodeEngine.txBytes += rawTxLen;
    }
#endif
    rawSendingType = RAW_SEND_NONE;
    // txGood feeds the primary num_packets_tx telemetry: JenCore frames are counted by jencoreRepeater/Companion.
    rawTxLen = 0;
}

#if NEXUS_ENABLE_JENCORE_SNIFFER || NEXUS_ENABLE_RNODE
static constexpr uint32_t JENCORE_TX_POLL_MS = 100; // a raw frame is on air: look again for a lost TX-done

bool RadioLibInterface::isMeshtasticOnOurChannels(size_t length)
{
    if (length <= sizeof(PacketHeader))
        return false;
    const PacketHeader &h = radioBuffer.header;
    return decodesOnOurChannels(h.from, h.to, h.id, h.channel, radioBuffer.payload, length - sizeof(PacketHeader));
}

JenCoreRelayThread::JenCoreRelayThread(RadioLibInterface *radio) : OSThread("JenCoreRelay"), radio(radio)
{
    disable();
}

void JenCoreRelayThread::wakeIn(uint32_t ms)
{
    enabled = true;
    setIntervalFromNow(ms);
}

int32_t JenCoreRelayThread::runOnce()
{
    return radio->jencoreRelayTick();
}

void RadioLibInterface::wakeJenCoreRelay()
{
    if (!jencoreRelayThread)
        return;
#if NEXUS_ENABLE_RNODE
    if (rnodeTxCount > 0) {
        jencoreRelayThread->wakeIn(1);
        return;
    }
#endif
#if NEXUS_ENABLE_JENCORE_SNIFFER
    if (!jencoreRepeater.hasPendingFrame())
        return;
    const uint32_t dueIn = jencoreRepeater.relayDueInMs();
    // A frame that is already due is being retried on its own backoff: pulling that forward would defeat it.
    if (dueIn == 0 && jencoreRelayThread->isArmed())
        return;
    jencoreRelayThread->wakeIn(dueIn + 1);
#endif
}

uint32_t RadioLibInterface::jencoreRelayTick()
{
#if NEXUS_ENABLE_JENCORE_SNIFFER
    maybeSendJenCoreFrame();
#endif
#if NEXUS_ENABLE_RNODE
    maybeSendRNodeFrame();
#endif

    const bool hasPending =
#if NEXUS_ENABLE_JENCORE_SNIFFER
        jencoreRepeater.hasPendingFrame() ||
#endif
#if NEXUS_ENABLE_RNODE
        (rnodeTxCount > 0) ||
#endif
        false;

    if (!hasPending)
        return jencoreRelayThread->disable();
    // On air now: the TX-done event wakes us again; this only covers a TX-done that never comes.
    if (isSending())
        return JENCORE_TX_POLL_MS;
#if NEXUS_ENABLE_JENCORE_SNIFFER
    if (jencoreRepeater.hasPendingFrame()) {
        // Due but deferred (radio or channel busy): come back after a random backoff. Otherwise at its deadline.
        return jencoreRepeater.isRelayDue() ? jencoreRepeater.busyBackoffMs(slotTimeMsec) : jencoreRepeater.relayDueInMs() + 1;
    }
#endif
    return JENCORE_TX_POLL_MS;
}
#endif

#if NEXUS_ENABLE_JENCORE_SNIFFER
static constexpr uint32_t JENCORE_IDENTITY_LOAD_MS = 5 * 1000; // identity ready early: discovery needs it
// Automatic ADVERT intervals are operator-configured (0 = disabled, both default OFF);
// see /nexus JENCORE ADVERT INTERVAL. A flood is re-sent by every node, so keep it rare.
static constexpr uint32_t JENCORE_ADVERT_RETRY_MS = 60 * 1000;           // no identity / no valid time
static constexpr uint32_t JENCORE_ADVERT_NUDGE_MS = 1000;                // radio busy: ask again
static constexpr uint32_t JENCORE_SERVICE_MS = 5 * 1000;                 // longest wait between housekeeping steps

/** Runs RadioLibInterface::jencoreAdvertTick() on its own schedule. */
class JenCoreAdvertThread : public concurrency::OSThread
{
  public:
    explicit JenCoreAdvertThread(RadioLibInterface *radio) : OSThread("JenCoreAdvert", JENCORE_IDENTITY_LOAD_MS), radio(radio)
    {
    }

  protected:
    int32_t runOnce() override { return radio->jencoreServiceTick(); }

  private:
    RadioLibInterface *radio;
};

size_t RadioLibInterface::formatContentionStats(char *buf, size_t len)
{
    ContentionStats s;
    s.mtRxGood = rxGood;
    s.mtRxBad = rxBad;
    s.mtTxGood = txGood;
    s.mtCadBusy = meshtasticCadBusy;
    s.mtTxAirtimeMs = meshtasticTxAirtimeMs;
    s.mtRxAirtimeMs = meshtasticRxAirtimeMs;
    s.mcSeen = jencoreRepeater.rxSeen;
    s.mcDup = jencoreRepeater.rxDup;
    s.mcRelayed = jencoreRepeater.txRelayed;
    s.mcDropped = jencoreRepeater.txDropped;
    s.mcDeferChannel = jencoreRepeater.deferChannel;
    s.mcDeferRadio = jencoreRepeater.deferRadio;
    s.mcTxAirtimeMs = jencoreRepeater.txAirtimeMs;
    s.mcRxAirtimeMs = jencoreRepeater.rxAirtimeMs;
    s.channelUtilPercent = airTime->channelUtilizationPercent();
    s.txUtilPercent = airTime->utilizationTXPercent();
    return ::formatContentionStats(buf, len, s);
}

uint32_t RadioLibInterface::jencoreServiceTick()
{
    uint32_t next = jencoreAdvertTick();
#if NEXUS_ENABLE_JENCORE_COMPANION
    if (jencoreRepeater.hasIdentity() && !jencoreCompanion.hasIdentity()) {
        jencoreCompanion.setIdentity(jencoreRepeater.getIdentitySeed(), jencoreRepeater.getIdentityPub());
    }
    if (jencoreCompanion.hasIdentity())
        jenCoreStore::loadContactsOnce(jencoreCompanion);

    jencoreCompanion.service();

    jenCoreStore::saveContactsIfChanged(jencoreCompanion);
#endif
    return next < JENCORE_SERVICE_MS ? next : JENCORE_SERVICE_MS;
}

bool RadioLibInterface::sendJenCoreAdvertNow(bool flood)
{
    if (!JenCoreRepeater::isJenCoreEnabled())
        return false;
    if (!jencoreRepeater.hasIdentity()) {
        uint8_t seed[jenCoreStore::SEED_LEN];
        if (!jenCoreStore::loadOrCreateSeed(seed, false))
            return false;
        for (int attempt = 0; !jencoreRepeater.setIdentitySeed(seed); attempt++) {
            if (attempt >= 8 || !jenCoreStore::loadOrCreateSeed(seed, true))
                return false;
        }
    }

    const uint32_t now = getValidTime(RTCQualityDevice);
    if (now == 0)
        return false;

    char fallbackName[20];
    const char *name = nexus::jen_core_policy::advertName(jenCoreVault::policy(), owner.long_name);
    if (name[0] == 0) {
        snprintf(fallbackName, sizeof(fallbackName), "JenCore-%04x", (unsigned)(nodeDB->getNodeNum() & 0xFFFF));
        name = fallbackName;
    }
    uint8_t raw[JenCoreRepeater::MAX_FRAME_LEN];
    jencoreRepeater.setNodeType(JenCoreRepeater::nodeTypeForRole(config.device.role));
    // FEAT2 firmware tag unless JENCORE ADVTAG OFF.
    const uint16_t feat2 = ::nexus::jen_core_policy::advertFeat2(jenCoreVault::policy(), JenCoreRepeater::ownFirmwareTag());
    size_t len = jencoreRepeater.buildAdvert(raw, sizeof(raw), name, now, flood, feat2);
    if (len == 0 || !jencoreRepeater.queueOwnFrame(raw, len)) {
        LOG_WARN("JenCore ADVERT not queued (len=%u)", (unsigned)len);
        return false;
    }
    LOG_INFO("JenCore manual %s ADVERT queued (%u bytes, name=%s)", flood ? "flood" : "zero-hop", (unsigned)len, name);
    const uint32_t queuedAt = millis();
    const uint32_t floodMin = JenCoreRepeater::getAdvertFloodMinutes();
    const uint32_t localMin = JenCoreRepeater::getAdvertLocalMinutes();
    if (flood && floodMin)
        nextJenCoreFloodAdvertMs = queuedAt + floodMin * 60000UL;
    if (!flood && localMin)
        nextJenCoreLocalAdvertMs = queuedAt + localMin * 60000UL;
    wakeJenCoreRelay();
    return true;
}

uint32_t RadioLibInterface::jencoreAdvertTick()
{
    if (!JenCoreRepeater::isJenCoreEnabled())
        return JENCORE_SERVICE_MS;
    if (!jencoreRepeater.hasIdentity()) {
        uint8_t seed[jenCoreStore::SEED_LEN];
        if (!jenCoreStore::loadOrCreateSeed(seed, false))
            return JENCORE_ADVERT_RETRY_MS;
        // A key JenCore rejects (public key starting 0x00/0xFF, ~1 in 128) is replaced by a fresh one.
        for (int attempt = 0; !jencoreRepeater.setIdentitySeed(seed); attempt++) {
            if (attempt >= 8 || !jenCoreStore::loadOrCreateSeed(seed, true))
                return JENCORE_ADVERT_RETRY_MS;
        }
        const uint8_t *pub = jencoreRepeater.getIdentityPub();
        LOG_INFO("JenCore identity ready, pub=%02x%02x%02x%02x...", pub[0], pub[1], pub[2], pub[3]);
    }

    // One of our frames is queued but not on air yet: nudge the relay thread until it goes. A nudge that finds
    // the relay already scheduled changes nothing, so the next tick can repeat it.
    if (jencoreRepeater.hasPendingOwnFrame()) {
        wakeJenCoreRelay();
        return JENCORE_ADVERT_NUDGE_MS;
    }

    const uint16_t localMin = JenCoreRepeater::getAdvertLocalMinutes();
    const uint16_t floodMin = JenCoreRepeater::getAdvertFloodMinutes();
    if (!localMin && !floodMin)
        return JENCORE_SERVICE_MS; // automatic adverts disabled

    const bool floodDue = floodMin && Throttle::deadlinePassed(nextJenCoreFloodAdvertMs);
    const bool localDue = localMin && Throttle::deadlinePassed(nextJenCoreLocalAdvertMs);
    if (!floodDue && !localDue) {
        const uint32_t now = millis();
        uint32_t wait = JENCORE_SERVICE_MS;
        if (floodMin) {
            const uint32_t toFlood = nextJenCoreFloodAdvertMs - now;
            if (toFlood < wait) wait = toFlood;
        }
        if (localMin) {
            const uint32_t toLocal = nextJenCoreLocalAdvertMs - now;
            if (toLocal < wait) wait = toLocal;
        }
        return wait;
    }

    // JenCore clients order adverts by timestamp, so it must be a real time - but any source will do.
    const uint32_t now = getValidTime(RTCQualityDevice);
    if (now == 0) {
        LOG_INFO("JenCore ADVERT postponed: no valid time yet");
        return JENCORE_ADVERT_RETRY_MS;
    }

    // A flood also reaches the direct neighbours, so it stands in for the local advert that is due with it.
    // JenCore clients ignore an advert without a name (BaseChatMesh::onAdvertRecv).
    char fallbackName[20];
    const char *name = nexus::jen_core_policy::advertName(jenCoreVault::policy(), owner.long_name);
    if (name[0] == 0) {
        snprintf(fallbackName, sizeof(fallbackName), "JenCore-%04x", (unsigned)(nodeDB->getNodeNum() & 0xFFFF));
        name = fallbackName;
    }
    uint8_t raw[JenCoreRepeater::MAX_FRAME_LEN];
    // The device role decides how JenCore sees us: a router is a repeater, anything else a companion to message.
    jencoreRepeater.setNodeType(JenCoreRepeater::nodeTypeForRole(config.device.role));
    // FEAT2 firmware tag unless JENCORE ADVTAG OFF.
    const uint16_t feat2 = ::nexus::jen_core_policy::advertFeat2(jenCoreVault::policy(), JenCoreRepeater::ownFirmwareTag());
    size_t len = jencoreRepeater.buildAdvert(raw, sizeof(raw), name, now, floodDue, feat2);
    if (len == 0 || !jencoreRepeater.queueOwnFrame(raw, len)) {
        LOG_WARN("JenCore ADVERT could not be built or queued");
        return JENCORE_ADVERT_RETRY_MS;
    }
    LOG_INFO("JenCore %s ADVERT queued (%u bytes, name=%s, ts=%u)", floodDue ? "flood" : "zero-hop", (unsigned)len, name,
             (unsigned)now);
    const uint32_t queuedAt = millis();
    if (floodDue && floodMin)
        nextJenCoreFloodAdvertMs = queuedAt + (uint32_t)floodMin * 60000UL;
    if (localMin)
        nextJenCoreLocalAdvertMs = queuedAt + (uint32_t)localMin * 60000UL;
    wakeJenCoreRelay();
    return JENCORE_ADVERT_NUDGE_MS;
}

void RadioLibInterface::refreshJenCoreAdvertSchedule()
{
    const uint32_t now = millis();
    const uint16_t localMin = JenCoreRepeater::getAdvertLocalMinutes();
    const uint16_t floodMin = JenCoreRepeater::getAdvertFloodMinutes();
    nextJenCoreLocalAdvertMs = localMin ? now + (uint32_t)localMin * 60000UL : 0;
    nextJenCoreFloodAdvertMs = floodMin ? now + (uint32_t)floodMin * 60000UL : 0;
    wakeJenCoreRelay();
}

void RadioLibInterface::maybeSendJenCoreFrame()
{
    if (!JenCoreRepeater::isJenCoreEnabled() || isSending() || !jencoreRepeater.hasPendingFrame() ||
        !jencoreRepeater.isRelayDue()) {
        return;
    }
    // A deferred frame is retried on a backoff; log the reason at most once a second.
    static uint32_t lastDeferLogMs = 0;
    const bool logDefer = !Throttle::isWithinTimespanMs(lastDeferLogMs, 1000);
    // MeshBeacon moves the radio to another preset for its packet: a JenCore frame sent now would go out on it.
    if (txQueue.getFront() && RadioTxHooks::holdsRadio(txQueue.getFront())) {
        if (logDefer) {
            LOG_DEBUG("JenCore TX deferred: radio held for a beacon");
            lastDeferLogMs = millis();
        }
        return;
    }
    // A permanent refusal would otherwise retry the same frame forever.
    if (!jencoreTxPossible()) {
        jencoreRepeater.dropPendingFrame();
        return;
    }
    // Over the duty cycle the frame waits; it is not a permanent refusal and must not fold a contention sample.
    if (!jencoreWithinDutyCycle()) {
        if (logDefer) {
            LOG_DEBUG("JenCore TX deferred: duty cycle");
            lastDeferLogMs = millis();
        }
        return;
    }
    uint8_t frame[JenCoreRepeater::MAX_FRAME_LEN];
    size_t len = jencoreRepeater.takePendingFrame(frame, sizeof(frame)); // checks an ADVERT's signature, radio listening
    if (len == 0) {
        return;
    }
    // Same listen-before-talk as the normal TX path. A busy radio or channel leaves the frame
    // queued (takePendingFrame copies, not clears) for the next jencoreRelayTick().
    const bool own = jencoreRepeater.pendingIsOwn();
    if (!isReceiving || !canSendImmediately()) {
        jencoreRepeater.deferRadio++;
        if (logDefer) {
            LOG_DEBUG("JenCore TX deferred: radio busy");
            lastDeferLogMs = millis();
        }
        return;
    }
    if (isChannelActive()) {
        jencoreRepeater.deferChannel++;
        if (logDefer) {
            LOG_DEBUG("JenCore TX deferred: channel busy");
            lastDeferLogMs = millis();
        }
        startReceive();
        return;
    }
    // The scan can dispatch a pending radio event (setStandby) that starts a normal TX: leave that one alone.
    if (isSending())
        return;
    rawSendingType = RAW_SEND_JENCORE;
    if (!sendRawFrame(frame, len)) {
        rawSendingType = RAW_SEND_NONE;
        startReceive(); // the channel scan left the radio in standby
        return;
    }
    LOG_INFO("JenCore TX %s: len=%u header=0x%02x path_len=0x%02x", own ? "own" : "relay", (unsigned)len, frame[0], frame[1]);
    if (!own)
        jencoreRepeater.markRelayed();
    jencoreRepeater.clearPendingFrame();
}
#else
void RadioLibInterface::maybeSendJenCoreFrame() {}
size_t RadioLibInterface::formatContentionStats(char *, size_t)
{
    return 0;
}
#endif

#if NEXUS_ENABLE_RNODE
bool RadioLibInterface::queueRNodeFrame(const uint8_t *bytes, size_t len)
{
    if (!bytes || len == 0 || len > MAX_LORA_PAYLOAD_LEN)
        return false;
    if (disabled || !config.lora.tx_enabled)
        return false;
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return false;
#endif
    if (rnodeTxCount >= RNODE_TX_QUEUE_SIZE)
        return false;

    memcpy(rnodeTxQueue[rnodeTxHead].buf, bytes, len);
    rnodeTxQueue[rnodeTxHead].len = len;
    rnodeTxHead = (rnodeTxHead + 1) % RNODE_TX_QUEUE_SIZE;
    rnodeTxCount++;

    wakeJenCoreRelay();
    return true;
}

void RadioLibInterface::maybeSendRNodeFrame()
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
    if (rnodeTxCount == 0 || isSending() || !isReceiving || !canSendImmediately())
        return;
    if (isChannelActive()) {
        startReceive();
        return;
    }

    RNodeTxEntry &entry = rnodeTxQueue[rnodeTxTail];
    rawSendingType = RAW_SEND_RNODE;
    if (sendRawFrame(entry.buf, entry.len)) {
        LOG_INFO("RNode TX: len=%u", (unsigned)entry.len);
        rnodeTxTail = (rnodeTxTail + 1) % RNODE_TX_QUEUE_SIZE;
        rnodeTxCount--;
    } else {
        rawSendingType = RAW_SEND_NONE;
        startReceive();
    }
}
#endif

meshtastic_MeshPacket *RadioLibInterface::handleTransmitInterrupt()
{
    // Null if we forced the device into standby, which already completed the send.
    meshtastic_MeshPacket *sent = detachSentPacket();
    if (!sent && isRawSending())
        completeRawSend();
    powerMon->clearState(meshtastic_PowerMon_State_Lora_TXOn); // But our transmitter is definitely off now
    return sent;
}

void RadioLibInterface::completeSending()
{
    finishSentPacket(detachSentPacket());
}

meshtastic_MeshPacket *RadioLibInterface::detachSentPacket()
{
    // Cleared first: printPacket() in finishSentPacket() can take a long time.
    auto p = sendingPacket;
    sendingPacket = NULL;
#ifdef LED_LORA
    digitalWrite(LED_LORA, LED_STATE_OFF);
#endif
    // Keep this behind `if (p)`: completeSending() also runs on every setStandby(), where a hook
    // undoing its own pre-TX switch would recurse back through reconfigure().
    if (p)
        RadioTxHooks::packetReleased(this, p);
    return p;
}

void RadioLibInterface::finishSentPacket(meshtastic_MeshPacket *p)
{
    if (!p)
        return;
    // Packet has been sent, count it toward our TX airtime utilization.
    uint32_t xmitMsec = (p->id == lastTxAirtimeId && lastTxAirtimeMs) ? lastTxAirtimeMs : getPacketTime(p);
    lastTxAirtimeMs = 0;
    logAirtimeSf(TX_LOG, xmitMsec, lastTxSf);
#if NEXUS_ENABLE_JENCORE_SNIFFER
    meshtasticTxAirtimeMs += xmitMsec;
#endif

    txGood++;
    if (!isFromUs(p))
        txRelay++;
    printPacket("Completed sending", p);

    // We are done sending that packet, release it
    packetPool.release(p);
}

/// Whether readData() came back with the chip's terminal flags still latched. Every driver decides a CRC or damaged-header
/// verdict BEFORE its clear and returns it after (SX126x asserts crcState one line past clearIrqStatus(); SX127x has no
/// early return at all), so those two codes mean the flags are already gone and clearing again could take the RX_DONE of a
/// frame that arrived meanwhile. Every other error - an Rx timeout, a failed SPI stream check or buffer read, a wrong
/// modem - returns before the clear, leaving the flags to be dropped by hand.
static bool readDataLeftIrqFlags(int16_t state)
{
    return state != RADIOLIB_ERR_NONE && state != RADIOLIB_ERR_CRC_MISMATCH && state != RADIOLIB_ERR_LORA_HEADER_DAMAGED;
}

void RadioLibInterface::handleReceiveInterrupt(const CapturedRxInfo *captured)
{
    PROF_SCOPE(RX_HANDLE);
    const bool wasCadHandoff = cadHandoffRxStart != 0;
    cadHandoffRxStart = 0; // this RX ends the wait either way; the outcome is logged below
    preambleHoldStart = 0; // likewise the reception a held preamble announced
    preambleHoldHeaderSeen = false;

    size_t length;
    if (captured) {
        length = captured->len; // the readout task already took the frame into radioBuffer
    } else {
        // when this is called, we should be in receive mode - if we are not, just jump out instead of bombing. Possible
        // Race Condition?
        if (!isReceiving) {
            LOG_ERROR("handleReceiveInterrupt called while not in rx mode");
            clearReadIrqs(); // nothing will read this frame out, and a latched RX_DONE holds DIO1 high
            return;
        }

        isReceiving = false;

        const bool haveFrame = iface->checkIrq(RADIOLIB_IRQ_RX_DONE) == 1;

        // A CAD handoff's RX window expired with nothing on air. There is no packet to read, so don't count
        // it as a bad one - the caller's rearmReceive() puts the radio back to listening.
        if (!haveFrame && iface->checkIrq(RADIOLIB_IRQ_TIMEOUT) == 1) {
            LOG_DEBUG_RADIO("CAD>RX empty");
            // Inside a handoff a damaged header's flags can be set alongside the timeout, both routed to DIO1:
            // clear them together, or the line stays asserted and the next frame's RX_DONE raises no edge. Plain
            // RX keeps leaving HEADER_ERR for checkStaleRxFlags() to judge.
            uint32_t endedIrqs = 1UL << RADIOLIB_IRQ_TIMEOUT;
            if (wasCadHandoff)
                endedIrqs |= cadHandoffRxErrorIrqs;
            iface->clearIrq(endedIrqs);
            return;
        }

        // The other frameless end of a handoff: a damaged header, raising CRC_ERR or HEADER_ERR with no RX_DONE
        // behind it. getPacketLength() would not be a frame's length here, so take the same exit as the empty
        // window, clearing what ended the RX instead of reading a packet that never arrived.
        if (wasCadHandoff && !haveFrame) {
            LOG_DEBUG_RADIO("CAD>RX damaged");
            iface->clearIrq(cadHandoffRxErrorIrqs);
            return;
        }

        // read the number of actually received bytes
        length = iface->getPacketLength();
    }

    if (wasCadHandoff) {
        LOG_DEBUG_RADIO("CAD>RX pkt");
        if (captured)
            handoffFrameEndedRx = true;
    }

    // Some drivers report this as a 16 bit value, so a bad readback can overrun radioBuffer in readData()
    if (length > sizeof(radioBuffer)) {
        LOG_ERROR("Ignore rx packet, bad length %u", (unsigned int)length);
        rxBad++;
        if (!captured) // for a captured frame the readout task's readData() already cleared them
            clearReadIrqs();
        return;
    }

    // Time the frame at the SF it arrived on: a side detector's frame is SF7/SF8, not the main SF (2x / 4x longer)
    uint8_t rxDetector = 0;
    if (captured) {
        if (captured->detectorValid)
            rxDetector = captured->detector;
    } else {
        (void)readRxDetector(rxDetector); // LR2021 only; the others leave 0 (the main detector)
    }
    timingSf = sfForRxDetector(rxDetector);
    rxCapturedHeader = captured; // null on the thread path, where the chip still holds this frame's status
    uint32_t rxMsec = getPacketTime(length, true);
    rxCapturedHeader = nullptr;
    timingSf = 0;

#ifndef DISABLE_WELCOME_UNSET
    if (config.lora.region == meshtastic_Config_LoRaConfig_RegionCode_UNSET) {
        LOG_WARN("lora rx disabled: Region unset");
        logAirtimeSf(RX_ALL_LOG, rxMsec, 0);
        if (!captured) // for a captured frame the readout task's readData() already cleared them
            clearReadIrqs();
        return;
    }
#endif

    int state = captured ? captured->state : readFrame(length);
    if (state == RX_FRAME_PARTIAL)
        return;
#if ARCH_PORTDUINO
    if (portduino_config.logoutputlevel == level_trace) {
        printBytes("Raw incoming packet: ", (uint8_t *)&radioBuffer, length);
    }
#endif
    if (rxFrameOverlapsTxStage(length) && state == RADIOLIB_ERR_NONE) { // called first: it tracks every readout
        // The chip's CRC covered what came over the air, not the buffer our payload was written into
        LOG_WARN("Drop rx packet, %u bytes: a TX payload was staged over its buffer while it arrived", (unsigned)length);
        rxBad++;
        logAirtimeSf(RX_ALL_LOG, rxMsec, 0);
        return;
    }
    if (state != RADIOLIB_ERR_NONE) {
        // Log PacketHeader similar to RadioInterface::printPacket so we can try to match RX errors to other packets in the logs.
        LOG_ERROR("Ignore rx packet, error=%d (maybe id=0x%08x fr=0x%08x to=0x%08x flags=0x%02x rxSNR=%g rxRSSI=%i "
                  "nextHop=0x%x relay=0x%x)",
                  state, radioBuffer.header.id, radioBuffer.header.from, radioBuffer.header.to, radioBuffer.header.flags,
                  captured ? captured->snr : iface->getSNR(), captured ? (long)captured->rssi : lround(iface->getRSSI()),
                  radioBuffer.header.next_hop, radioBuffer.header.relay_node);
        rxBad++;

        logAirtimeSf(RX_ALL_LOG, rxMsec, 0);
        // Only where readData() returned before its own clear. A CRC mismatch is the common error on a noisy
        // channel and comes back with the flags already cleared, so clearing again would drop the RX_DONE of a
        // frame that completed while this error was being logged. The task clears its own failed reads, so a
        // captured frame is never ours to clear.
        if (!captured && readDataLeftIrqFlags(state))
            clearReadIrqs();

    } else {
        // For packets built from this frame outside the normal path below (JenCore, raw tunnel); the
        // multi-SF branch refines it once it knows the detector.
        lastRxSfTier = rxSfTierFor(captured && captured->detectorValid ? captured->detector : 0);
#if HAS_NEXUS
        const bool multiSF = meshtastic::nexusModule && meshtastic::nexusModule->multiSFConfig.enabled;
#else
        const bool multiSF = false;
#endif
#if HAS_NEXUS
        if (multiSF) {
            // The readout task already captured which detector matched, at the only point that read is
            // guaranteed fresh; a live re-read here would describe whatever the chip has moved on to.
            const bool usedCaptured = captured && captured->detectorValid;
            const uint8_t tier = usedCaptured ? meshtastic::nexusModule->multiSFProtocolForDetector(captured->detector)
                                               : readRxTierProtocol();
            // readRxTierProtocol() refreshed lastRxDetectorIndex() on the live path
            lastRxSfTier = rxSfTierFor(usedCaptured ? captured->detector : lastRxDetectorIndex());
            // "captured=0" means the live (uncaptured) path ran, which only happens when the readout
            // task did not hand this frame to us.
            LOG_DEBUG("LR2021 multi-SF frame: captured=%d detector=%u tier=%u len=%u", (int)usedCaptured,
                      (unsigned)(usedCaptured ? captured->detector : 0xFF), (unsigned)tier, (unsigned)length);
            if (meshtastic::nexus::isSharedTier(tier)) {
                // One detector carries several protocols on the same SF/sync. Classify by frame
                // content, like the non-multi-SF 0x12 path. TRIPLESHARED falls through to the
                // Meshtastic parser when neither matches; DOUBLESHARED drops such a frame.
                const float snr = captured ? captured->snr : iface->getSNR();
                const int32_t rssi = captured ? captured->rssi : (int32_t)lround(iface->getRSSI());
                bool handled = false;
#if NEXUS_ENABLE_JENCORE_SNIFFER
                JenCoreRepeater::FrameInfo mcInfo;
                if (JenCoreRepeater::isJenCoreEnabled() &&
                    jencoreRepeater.looksLikeJenCoreFrame((const uint8_t *)&radioBuffer, length, nodeDB->getNodeNum(),
                                                          &mcInfo) &&
                    !isMeshtasticOnOurChannels(length)) {
                    if (JenCoreRepeater::isFrameRegionAllowed((const uint8_t *)&radioBuffer, length)) {
                        rxGood++;
#if NEXUS_ENABLE_JENCORE_COMPANION
                        jencoreCompanion.handleFrame((const uint8_t *)&radioBuffer, length, snr, rssi,
                                                     getLastRxFrequencyError(), getLastRxCodingRate());
#endif
                        jencoreRepeater.handleReceivedFrame((const uint8_t *)&radioBuffer, length, snr,
                                                            getPacketTime(length, false), rssi, getLastRxFrequencyError(),
                                                            getLastRxCodingRate());
                        jencoreRepeater.rxAirtimeMs += rxMsec;
                        wakeJenCoreRelay();
                    } else {
                        LOG_DEBUG("JenCore frame dropped: region scope mismatch");
                    }
                    handled = true;
                }
#endif
#if NEXUS_ENABLE_RNODE
                if (!handled && rnodeEngine.getMode() != RNODE_MODE_OFF) {
                    // Keep the content heuristic here: the detector says "0x12 family", not RNode.
                    const bool isOurMeshPacket = (rnodeEngine.getMode() == RNODE_MODE_BRIDGE ||
                                                  rnodeEngine.getMode() == RNODE_MODE_MICRORETICULUM) &&
                                                 ((length >= sizeof(PacketHeader) &&
                                                   (radioBuffer.header.to == nodeDB->getNodeNum() ||
                                                    radioBuffer.header.from == nodeDB->getNodeNum())) ||
                                                  isMeshtasticOnOurChannels(length));
                    if (!isOurMeshPacket &&
                        rnodeEngine.handleReceivedRadioPacket((const uint8_t *)&radioBuffer, length, snr, rssi)) {
                        rxGood++;
                        handled = true;
                    }
                }
#endif
                if (handled || tier == meshtastic::nexus::TIER_DOUBLESHARED) {
                    if (!handled)
                        rxGood++;
                    logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
                    return;
                }
                // TRIPLESHARED: fall through so a Meshtastic frame on 0x12 parses normally.
            } else if (tier != meshtastic::nexus::TIER_MESHTASTIC) {
                rxGood++;
                const float snr = captured ? captured->snr : iface->getSNR();
                const int32_t rssi = captured ? captured->rssi : (int32_t)lround(iface->getRSSI());
                if (tier == meshtastic::nexus::TIER_RNODE) {
#if NEXUS_ENABLE_RNODE
                    if (rnodeEngine.getMode() != RNODE_MODE_OFF)
                        (void)rnodeEngine.handleReceivedTierPacket((const uint8_t *)&radioBuffer, length, snr, rssi);
#else
                    LOG_WARN("MultiSF: RNode tier but NEXUS_ENABLE_RNODE is off");
#endif
                } else if (tier == meshtastic::nexus::TIER_MESHCORE) {
#if NEXUS_ENABLE_JENCORE_SNIFFER
                    if (JenCoreRepeater::isJenCoreEnabled() && JenCoreRepeater::isFrameRegionAllowed((const uint8_t *)&radioBuffer, length)) {
#if NEXUS_ENABLE_JENCORE_COMPANION
                        jencoreCompanion.handleFrame((const uint8_t *)&radioBuffer, length, snr, rssi,
                                                     getLastRxFrequencyError(), getLastRxCodingRate());
#endif
                        jencoreRepeater.handleReceivedFrame((const uint8_t *)&radioBuffer, length, snr,
                                                            getPacketTime(length, false), rssi, getLastRxFrequencyError(),
                                                            getLastRxCodingRate());
                        jencoreRepeater.rxAirtimeMs += rxMsec;
                        wakeJenCoreRelay();
                    }
#else
                    LOG_WARN("MultiSF: MeshCore tier but NEXUS_ENABLE_JENCORE_SNIFFER is off");
#endif
                } else {
                    LOG_WARN("MultiSF: unknown tier protocol %u", tier);
                }
                logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
                return;
            }
        }
#endif
#if NEXUS_ENABLE_JENCORE_SNIFFER
        // Experimental JenCore interop: a JenCore frame has no PacketHeader, so it
        // must be intercepted before the PacketHeader interpretation below. When enabled, such
        // frames are logged and (optionally) flood-relayed, and never enter the local router.
        JenCoreRepeater::FrameInfo mcInfo;
        if (!multiSF && JenCoreRepeater::isJenCoreEnabled() &&
            jencoreRepeater.looksLikeJenCoreFrame((const uint8_t *)&radioBuffer, length, nodeDB->getNodeNum(), &mcInfo) &&
            !isMeshtasticOnOurChannels(length)) {
            if (!JenCoreRepeater::isFrameRegionAllowed((const uint8_t *)&radioBuffer, length)) {
                LOG_DEBUG("JenCore frame dropped: region scope mismatch");
                logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
                return;
            }
            // A frame the readout task captured carries its own SNR/RSSI; the chip may already be on the next frame.
            const float snr = captured ? captured->snr : iface->getSNR();
            const int32_t rssi = captured ? captured->rssi : (int32_t)lround(iface->getRSSI());
            LOG_INFO("JenCore frame: len=%u route=%u type=0x%02x path=%u/%u payload=%u snr=%g rssi=%d", (unsigned)length,
                     mcInfo.route_type, mcInfo.payload_type, mcInfo.path_hash_count, mcInfo.path_hash_size, mcInfo.payload_len,
                     snr, (int)rssi);
#if NEXUS_ENABLE_JENCORE_COMPANION
            jencoreCompanion.handleFrame((const uint8_t *)&radioBuffer, length, snr, rssi, getLastRxFrequencyError(),
                                          getLastRxCodingRate());
#endif
            jencoreRepeater.handleReceivedFrame((const uint8_t *)&radioBuffer, length, snr, getPacketTime(length, false), rssi,
                                                getLastRxFrequencyError(), getLastRxCodingRate());
            wakeJenCoreRelay(); // when the adaptive relay delay elapses
            logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
            jencoreRepeater.rxAirtimeMs += rxMsec;
            return; // do not deliver to the local router
        }
        meshtasticRxAirtimeMs += rxMsec;
#endif
#if NEXUS_ENABLE_RNODE
        if (!multiSF && rnodeEngine.getMode() != RNODE_MODE_OFF) {
            const bool isOurMeshPacket = (rnodeEngine.getMode() == RNODE_MODE_BRIDGE ||
                                          rnodeEngine.getMode() == RNODE_MODE_MICRORETICULUM) &&
                                         ((length >= sizeof(PacketHeader) &&
                                           (radioBuffer.header.to == nodeDB->getNodeNum() ||
                                            radioBuffer.header.from == nodeDB->getNodeNum())) ||
                                          isMeshtasticOnOurChannels(length));
            if (!isOurMeshPacket &&
                rnodeEngine.handleReceivedRadioPacket((const uint8_t *)&radioBuffer, length, iface->getSNR(),
                                                      (int32_t)lround(iface->getRSSI()))) {
                logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
                return; // Handled by Reticulum RNode engine, do not deliver to local router
            }
        }
#endif
        // Skip the 4 headers that are at the beginning of the rxBuf
        int32_t payloadLen = length - sizeof(PacketHeader);

        // check for short packets
        if (payloadLen < 0) {
            LOG_WARN("Ignore received packet too short");
            rxBad++;
            logAirtimeSf(RX_ALL_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
        } else {
            rxGood++;
            lastRxGoodMs = millis();
            // altered packet with "from == 0" can do Remote Node Administration without permission
            if (radioBuffer.header.from == 0) {
                LOG_WARN("Ignore received packet without sender");
                return;
            }

            // Note: we deliver _all_ packets to our router (i.e. our interface is intentionally promiscuous).
            // This allows the router and other apps on our node to sniff packets (usually routing) between other
            // nodes.
            meshtastic_MeshPacket *mp = packetPool.allocZeroed();
            if (!mp) {
                logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));
                return;
            }

            // Keep the assigned fields in sync with src/mqtt/MQTT.cpp:onReceiveProto
            mp->from = radioBuffer.header.from;
            mp->to = radioBuffer.header.to;
            mp->id = radioBuffer.header.id;
            mp->channel = radioBuffer.header.channel;
            assert(HOP_MAX <= PACKET_FLAGS_HOP_LIMIT_MASK); // If hopmax changes, carefully check this code
            mp->hop_limit = radioBuffer.header.flags & PACKET_FLAGS_HOP_LIMIT_MASK;
            mp->hop_start = (radioBuffer.header.flags & PACKET_FLAGS_HOP_START_MASK) >> PACKET_FLAGS_HOP_START_SHIFT;
            mp->want_ack = !!(radioBuffer.header.flags & PACKET_FLAGS_WANT_ACK_MASK);
            mp->via_mqtt = !!(radioBuffer.header.flags & PACKET_FLAGS_VIA_MQTT_MASK);
            // If hop_start is not set, next_hop and relay_node are invalid (firmware <2.3)
            mp->next_hop = mp->hop_start == 0 ? NO_NEXT_HOP_PREFERENCE : radioBuffer.header.next_hop;
            mp->relay_node = mp->hop_start == 0 ? NO_RELAY_NODE : radioBuffer.header.relay_node;

            if (captured) {
                mp->rx_sf_tier = rxSfTierFor(captured->detectorValid ? captured->detector : 0);
                // What addReceiveMetadata() reads, read by the task before the next frame could replace it
                if (meshtastic::nexusModule && meshtastic::nexusModule->altModem.mode != 0)
                    mp->rx_snr = meshtastic::NexusModule::altPseudoSnr((float)captured->rssi);
                else
                    mp->rx_snr = captured->snr;
                mp->rx_rssi = captured->rssi;
                mp->has_rx_rssi = true;
                mp->rx_frequency_error = captured->frequencyError;
                if (captured->headerInfoValid)
                    mp->rx_coding_rate = captured->rxCR;
            } else {
                addReceiveMetadata(mp);
                mp->rx_sf_tier = rxSfTierFor(lastRxDetectorIndex()); // the LR2021 one just read the detector
                lastRxSfTier = mp->rx_sf_tier;
            }

            mp->which_payload_variant =
                meshtastic_MeshPacket_encrypted_tag; // Mark that the payload is still encrypted at this point
            assert(((uint32_t)payloadLen) <= sizeof(mp->encrypted.bytes));
            memcpy(mp->encrypted.bytes, radioBuffer.payload, payloadLen);
            mp->encrypted.size = payloadLen;

            printPacket("Lora RX", mp);

#ifdef LED_LORA
            loraRxPacketObservable.notifyObservers(mp->from);
#endif

            logAirtimeSf(RX_LOG, rxMsec, (uint8_t)(lastRxSfTier & 0x0F));

            deliverToReceiver(mp);
        }
    }
}

void RadioLibInterface::startReceive()
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
#ifdef MESHTASTIC_RX_READOUT_TASK
    if (!rxReadoutTaskTried)
        startRxReadoutTask();
#endif
    isReceiving = true;
    // Drivers only reach here once the chip actually accepted the RX start, so the radio is alive again.
    // This is the sole place the recovery ladder is cleared - nothing short of an armed RX counts as fixed.
    rxOffline = false;
    chipRecoveryFailures = 0;
    rxFlagsSeenMs = 0;
    rxFlagsSeenHeader = false;
    rxFlagsSeenValidHeader = false;
    powerMon->setState(meshtastic_PowerMon_State_Lora_RXOn);
#if NEXUS_ENABLE_JENCORE_SNIFFER
    if (!jencoreAdvertThread) {
        // Both automatic advert schedules are OFF by default (interval 0). Only arm the timers that
        // the operator enabled, using their configured interval.
        const uint32_t now = millis();
        const uint16_t localMin = JenCoreRepeater::getAdvertLocalMinutes();
        const uint16_t floodMin = JenCoreRepeater::getAdvertFloodMinutes();
        nextJenCoreLocalAdvertMs = localMin ? now + (uint32_t)localMin * 60000UL : 0;
        nextJenCoreFloodAdvertMs = floodMin ? now + (uint32_t)floodMin * 60000UL : 0;
        jencoreAdvertThread = new JenCoreAdvertThread(this);
    }
#endif
#if NEXUS_ENABLE_JENCORE_SNIFFER || NEXUS_ENABLE_RNODE
    if (!jencoreRelayThread) {
        jencoreRelayThread = new JenCoreRelayThread(this);
    }
#endif
#if NEXUS_ENABLE_RNODE_TCP && HAS_WIFI
    if (!rnodeTcpServer) {
        rnodeTcpServer = new RNodeTcpServer();
        rnodeTcpServer->init();
    }
#endif
}

#if NEXUS_ENABLE_JENWAN
bool RadioLibInterface::beginExternalRadioUse()
{
    if (externalRadioOwner)
        return false;

    // Let an in-flight TX finish; RX can be safely stood down. A frame arriving now
    // is lost either way once the chip is handed to LoRaWAN.
    for (int i = 0; i < 50 && isSending(); i++)
        delay(10);
    if (isSending())
        return false;

    externalRadioOwner = true;
    {
        RadioSequence seq(this);
        disableInterrupt();
        if (iface) {
            iface->clearIrq((1UL << RADIOLIB_IRQ_RX_DONE) | (1UL << RADIOLIB_IRQ_CRC_ERR) |
                            (1UL << RADIOLIB_IRQ_HEADER_VALID) | (1UL << RADIOLIB_IRQ_HEADER_ERR) |
                            (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED));
            iface->standby();
        }
    }
    enabled = false;
    setInterval(0x7FFFFFFF);
    return true;
}

void RadioLibInterface::endExternalRadioUse()
{
    if (!externalRadioOwner)
        return;
    externalRadioOwner = false;
    {
        RadioSequence seq(this);
        if (iface)
            iface->clearIrq((1UL << RADIOLIB_IRQ_RX_DONE) | (1UL << RADIOLIB_IRQ_CRC_ERR) |
                            (1UL << RADIOLIB_IRQ_HEADER_VALID) | (1UL << RADIOLIB_IRQ_HEADER_ERR) |
                            (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED));
    }
    if (!reconfigure())
        LOG_ERROR("JenWAN: radio restore failed");
    enabled = true;
    setIntervalFromNow(0);
}
#endif

void RadioLibInterface::pollMissedIrqs()
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
    // RadioLibInterface::enableInterrupt uses EDGE-TRIGGERED interrupts. Poll as a backup to catch missed edges.
    // The main loop's flag reads are a sequence too: an LR11x0/LR20x0 status read zeroes RadioLib's per-Module SPI widths
    // for its transfer, so a readout landing inside one would take the chip's status bytes for the frame length.
    RadioSequence seq(this);
    if (isReceiving) {
        checkRxDoneIrqFlag();
        checkCadHandoffTimeout();
        checkStaleRxFlags();
    }
    if (isSending()) { // raw (JenCore) frames too, or a missed TX_DONE latches rawSending forever
        checkTxDoneIrqFlag();
    }
}

bool RadioLibInterface::resetAGC()
{
    // Base implementation: no-op. Override in chip-specific subclasses.
    return false;
}

void RadioLibInterface::noteCadHandoffToRx()
{
    LOG_DEBUG_RADIO("CAD>RX started");
    cadHandedToRx = true;
    // Same clock Throttle compares against, so a native test can drive both across the wrap. 0 is the
    // "none outstanding" sentinel and getMillis() does land on it once per wrap, so step past it.
    const uint32_t now = Time::getMillis();
    cadHandoffRxStart = now ? now : 1;
}

bool RadioLibInterface::irqPolledOverUsb() const
{
#ifdef ARCH_PORTDUINO
    return portduino_config.lora_spi_dev == "ch341";
#else
    return false;
#endif
}

void RadioLibInterface::rearmReceive()
{
    // The flag is spent here, so every later call takes the full path - including RX_DONE after a
    // handoff, whose bounded RX has already dropped the chip to standby.
    if (!cadHandedToRx) {
        if (!resumeRunningReceive())
            startReceive();
        return;
    }
    cadHandedToRx = false;
    // Same order the drivers' own startReceive() uses: mark receiving BEFORE arming, or an ISR that
    // fires in between reaches handleReceiveInterrupt() while isReceiving is still false and is dropped.
    RadioLibInterface::startReceive();
    enableInterrupt(isrRxLevel0);
    // The line is not known-low here, and the ISR is rising-edge: catch an RX_DONE that beat the arm.
    checkRxDoneIrqFlag();
}

bool RadioLibInterface::cadHandoffRxEnded()
{
    const uint32_t endIrqs = (1UL << RADIOLIB_IRQ_TIMEOUT) | cadHandoffRxErrorIrqs;
    return cadHandoffRxStart && (iface->getIrqFlags() & iface->getIrqMapped(endIrqs));
}

void RadioLibInterface::checkCadHandoffTimeout()
{
    // Backstop to the chip's own cadTimeout, which is the primary bound. Doubled so the hardware always
    // expires first; this only catches an RX whose timer stopped on a header that never completed.
    const uint32_t maxPacketTimeMsec = getPacketTime(meshtastic_Constants_DATA_PAYLOAD_LEN + sizeof(PacketHeader));
    if (cadHandoffRxStart && Throttle::hasElapsed(cadHandoffRxStart, 2 * maxPacketTimeMsec)) {
        LOG_WARN("CAD>RX timeout");
        cadHandoffRxStart = 0;
        // Reached from the main loop, which holds no sequence of its own: a readout landing inside this
        // re-arm would clear the flags it sets up, exactly as it would on the radio thread's paths.
        RadioSequence seq(this);
        startReceive();
    }
}

void RadioLibInterface::checkStaleRxFlags()
{
    // A handoff RX has its own timeout, and a pending RX_DONE is about to clear every flag itself.
    if (cadHandoffRxStart)
        return;
    // The flag read, the verdict drawn from it and the re-arm or clear that follows are one sequence: a readout
    // in between retires the very flags being judged, so the verdict would be drawn on flags that are gone.
    RadioSequence seq(this);
    const uint32_t irq = iface->getIrqFlags();
    if (irq & iface->getIrqMapped(1UL << RADIOLIB_IRQ_RX_DONE))
        return;
    const bool validSeen = irq & iface->getIrqMapped(1UL << RADIOLIB_IRQ_HEADER_VALID);
    // HEADER_ERR counts on its own: on SX1280 it leaves RX wedged with no RX_DONE or TIMEOUT to follow.
    const bool errSeen = irq & iface->getIrqMapped(1UL << RADIOLIB_IRQ_HEADER_ERR);
    const bool headerSeen = validSeen || errSeen;
    const bool preambleSeen = irq & iface->getIrqMapped(1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED);
    if (!headerSeen && !preambleSeen) {
        rxFlagsSeenMs = 0;
        rxFlagsSeenHeader = false;
        rxFlagsSeenValidHeader = false;
        return;
    }
    // A header's window starts when the header shows, not when an earlier bare preamble did - and a valid
    // header's starts over a failed header's, whose flag stays latched beside it and is not this frame's.
    if (!rxFlagsSeenMs || (headerSeen && !rxFlagsSeenHeader) || (validSeen && !rxFlagsSeenValidHeader)) {
        rxFlagsSeenMs = Time::skipZero(Time::getMillis());
        rxFlagsSeenHeader = headerSeen;
        rxFlagsSeenValidHeader = validSeen;
        return;
    }

    const uint32_t maxPacketTimeMsec = getPacketTime(meshtastic_Constants_DATA_PAYLOAD_LEN + sizeof(PacketHeader));
    switch (staleRxFlagAction(validSeen, errSeen, headerErrWedgesRx(), Time::getMillis() - rxFlagsSeenMs, maxPacketTimeMsec)) {
    case StaleRxFlagAction::Keep:
        break;
    case StaleRxFlagAction::Rearm:
        LOG_DEBUG("RX header stale, re-arm");
        startReceive(); // clears rxFlagsSeenMs
        break;
    case StaleRxFlagAction::ClearHeaderErr: {
        // A clear never aborts a reception, unlike the standby inside startReceive().
        // Which detector (0=main, 1-3=side) the failed header came in on, read before the clear
        // below retires it. A header error on a side detector's SF means the chip is locking onto
        // something there but failing to decode it - a different problem than the table never
        // being programmed at all.
        uint8_t staleDetector = 0;
        const bool staleDetectorValid = readRxDetector(staleDetector);
        if (staleDetectorValid)
            LOG_DEBUG("RX header err stale, cleared (detector=%u)", (unsigned)staleDetector);
        else
            LOG_DEBUG("RX header err stale, cleared (detector=?)");
        if (validSeen) { // a valid header beside it keeps the window this error did not start
            iface->clearIrq(1UL << RADIOLIB_IRQ_HEADER_ERR);
            break;
        }
        // The failed frame's own preamble is latched beside its error. Retiring one and not the other
        // leaves the next send's receiveDetected() holding TX a max packet over a frame already dead -
        // a wait the re-arm this replaces never cost, because its standby cleared both flags at once.
        iface->clearIrq((1UL << RADIOLIB_IRQ_HEADER_ERR) | (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED));
        rxFlagsSeenMs = 0;
        rxFlagsSeenHeader = false;
        rxFlagsSeenValidHeader = false;
        break;
    }
    case StaleRxFlagAction::ClearPreamble: {
        // Also a clear, so also safe over a frame that may be arriving behind it.
        // See the comment on ClearHeaderErr above - same question, for a preamble that never got
        // as far as a header.
        uint8_t staleDetector = 0;
        const bool staleDetectorValid = readRxDetector(staleDetector);
        if (staleDetectorValid)
            LOG_DEBUG("RX preamble stale, cleared (detector=%u)", (unsigned)staleDetector);
        else
            LOG_DEBUG("RX preamble stale, cleared (detector=?)");
        iface->clearIrq(1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED);
        rxFlagsSeenMs = 0;
        rxFlagsSeenHeader = false;
        rxFlagsSeenValidHeader = false;
        break;
    }
    }
}

void RadioLibInterface::sampleChipState()
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
    // Internal throttle: NexusModule::runOnce() also fires early on activity
    // (setIntervalFromNow), so keep the effective sample rate at ~1 Hz regardless.
    if (Throttle::isWithinTimespanMs(lastChipStateMs, CHIP_STATE_SAMPLE_INTERVAL_MS))
        return;
    lastChipStateMs = Time::getMillis();

    uint8_t state;
    if (sendingPacket) {
        state = CHIP_TX; // software knows TX exactly; don't touch SPI mid-transmit
    } else if (rxOffline) {
        state = CHIP_RXOFF; // RX re-arm failing - chip state can't be trusted, count separately
    } else {
        state = readChipState();
        if (state >= CHIP_STATE_COUNT)
            state = CHIP_UNK;
    }

    chipStateCount[state]++;
    chipStateTotal++;
}

uint8_t RadioLibInterface::readChipState()
{
    return CHIP_UNK; // families without a status read override this
}

void RadioLibInterface::periodicRadioMaintenance()
{
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
    // Every startReceive() call site is event-driven (RX/TX ISR, the CAD-busy branch, reconfigure), and a
    // radio left with RX off can no longer raise an RX interrupt - on a node with nothing to transmit
    // nothing would ever re-arm it. This periodic tick is that retry; maybeRecoverChipStateLoss() throttles.
    if (rxOffline) {
        LOG_WARN("Radio RX offline, retrying");
        RadioSequence seq(this); // a re-init and the arm that follows it are one sequence
        if (maybeRecoverChipStateLoss())
            startReceive();
        return; // a chip just re-inited (or still dead) has no use for an AGC reset this tick
    }
    // resetAGC() ends in startReceive(), whose standby would run a queued packet's TX delay, start it and cut it off.
    if (hasQueuedTx())
        return;

    checkRxSilenceWatchdog();

    // Nexus feature DISABLE_AGC_RESET (FEATURES bit2): skip the periodic AGC reset
    // when the operator has it ON. Only gates this call - the RX re-arm ladder above
    // is untouched (a deaf chip must still recover regardless of feature state).
    if (meshtastic::nexusModule &&
        (meshtastic::nexusModule->getNexusFeaturesHex() & meshtastic::FEATURE_DISABLE_AGC_RESET)) {
        return;
    }

    // A radio that is still decoding packets has gain that isn't stuck
    const bool hearing = lastRxGoodMs && Throttle::isWithinTimespanMs(lastRxGoodMs, AGC_IDLE_RESET_MS);
    if (hearing && lastAgcResetMs && Throttle::isWithinTimespanMs(lastAgcResetMs, AGC_FORCED_RESET_MS))
        return;
    // resetAGC() is a sequence end to end - warm sleep, RC standby, CALIBRATE_ALL, the re-applied settings and
    // the startReceive() that resumes - and the chip is not readable for any of it. Its own mid-packet bail is a
    // point check, so it cannot exclude a readout that starts just after it: the lock is what does.
    bool agcReset = false;
    {
        RadioSequence seq(this);
        agcReset = resetAGC();
    }
    if (agcReset) {
        const uint32_t now = millis();
        lastAgcResetMs = now ? now : 1;
    }
}

void RadioLibInterface::checkRxSilenceWatchdog()
{
    const uint32_t now = Time::skipZero(Time::getMillis());
    // A CRC failure counts as hearing too: the chip demodulated a frame and raised its interrupt.
    const uint32_t rxCount = rxGood + rxBad;
    if (!rxSilentSinceMs || rxCount != rxWatchdogRxCount) {
        if (rxWatchdogRearms)
            LOG_INFO("RX watchdog: reception resumed %us after re-arm %u", (unsigned)((now - rxWatchdogArmMs) / 1000),
                     (unsigned)rxWatchdogRearms);
        rxWatchdogRxCount = rxCount;
        rxWatchdogTxCount = txGood;
        rxSilentSinceMs = rxWatchdogArmMs = now;
        rxWatchdogRearms = 0;
        return;
    }
    // A send already took the chip through standby and a fresh RX arm, which is all the watchdog would do.
    if (txGood != rxWatchdogTxCount) {
        rxWatchdogTxCount = txGood;
        rxWatchdogArmMs = now;
        return;
    }
    if (Throttle::isWithinTimespanMs(rxWatchdogArmMs, RX_SILENCE_WATCHDOG_MS))
        return;

    uint8_t mode = 0xFF;
    bool inRx = false;
    uint32_t irq = 0;
    {
        // The mode read, the verdict and the re-arm are one sequence, as in checkStaleRxFlags().
        RadioSequence seq(this);
        if (!isReceiving || isSending() || cadHandoffRxStart || isActivelyReceiving())
            return; // looked at again next tick
        if (!readRxWatchdogChipMode(mode, inRx))
            return;
        irq = iface->getIrqFlags();
        startReceive();
    }
    rxWatchdogArmMs = now;
    const bool report = !rxWatchdogRearms || !inRx; // once per silence, and every time the chip was found out of RX
    if (rxWatchdogRearms < UINT16_MAX)
        rxWatchdogRearms++;

    char msg[120];
    const int len = snprintf(msg, sizeof(msg), "RXWD: silent %um, chip mode=%u (%s), irq=0x%lx, re-armed%s. rx=%lu/%lu tx=%lu",
                             (unsigned)((now - rxSilentSinceMs) / 60000), (unsigned)mode, inRx ? "RX" : "NOT RX",
                             (unsigned long)irq, rxOffline ? " FAILED" : "", (unsigned long)rxGood, (unsigned long)rxBad,
                             (unsigned long)txGood);
    LOG_WARN("%s (re-arm %u)", msg, (unsigned)rxWatchdogRearms);
    if (report && len > 0 && meshtastic::nexusModule)
        meshtastic::nexusModule->sendToNexusChannel(msg, (size_t)len < sizeof(msg) ? (size_t)len : sizeof(msg) - 1);
}

bool RadioLibInterface::maybeRecoverChipStateLoss()
{
    // One attempt per window: the transient resets this recovers from need a single re-init, and a
    // chip that stays dead must not stall the TX/RX paths with a begin() attempt on every call
    if (lastChipRecoveryMs && Throttle::isWithinTimespanMs(lastChipRecoveryMs, 30 * 1000UL)) {
        LOG_DEBUG("Radio recovery suppressed, %us since the last attempt", (Time::getMillis() - lastChipRecoveryMs) / 1000);
        return false;
    }

    // The ladder counts re-arms, not re-inits: only RadioLibInterface::startReceive() clears the count, and
    // only once the chip really accepted RX. Judging the previous attempt here - a throttle window later,
    // after its retry - is what stops a begin() that succeeded while leaving RX dead from crediting itself.
    if (chipRecoveryFailures >= MAX_CHIP_RECOVERY_FAILURES && rebootAtMsec == 0) {
        // Attempts are a throttle window apart, so this is minutes of a provably deaf chip. begin() alone
        // clearly isn't reviving it; reboot to re-run init(), which redoes the power-on sequence it skips.
        LOG_ERROR("Radio still deaf after %u re-inits, rebooting", chipRecoveryFailures);
        rebootAtMsec = Time::timerEndsAtMillis(DEFAULT_REBOOT_SECONDS * 1000);
    }
    chipRecoveryFailures++;

    lastChipRecoveryMs = Time::skipZero(Time::getMillis());
    RECORD_CRITICALERROR(meshtastic_CriticalErrorCode_INVALID_RADIO_SETTING);
    LOG_ERROR("Radio chip state lost mid-operation, re-init");
    RadioSequence seq(this); // begin() and the chip setup behind it must not be split by a readout
    bool recovered = recoverChipStateLoss();
    LOG_INFO("Radio re-init %s", recovered ? "succeeded" : "failed");
    return recovered;
}

void RadioLibInterface::clearReadIrqs()
{
    // Everything readData() would have cleared: a HEADER_VALID left latched times the next frame's stale-flag
    // window from this dead frame, so checkStaleRxFlags() re-arms over the next frame instead of behind it.
    iface->clearIrq((1UL << RADIOLIB_IRQ_RX_DONE) | (1UL << RADIOLIB_IRQ_CRC_ERR) | (1UL << RADIOLIB_IRQ_HEADER_VALID) |
                    (1UL << RADIOLIB_IRQ_HEADER_ERR) | (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED));
    discardUnreadRxFrame();
}

bool RadioLibInterface::checkRxDoneIrqFlag()
{
    if (iface->checkIrq(RADIOLIB_IRQ_RX_DONE)) {
        if (wakeRxReadout()) { // the readout task takes it, and notifies ISR_RX itself
            LOG_WARN("caught missed RX_DONE, woke the readout task");
            return true;
        }
        LOG_WARN("caught missed RX_DONE");
        notify(ISR_RX, true);
        return true;
    }
    return false;
}

#ifdef MESHTASTIC_RX_READOUT_TASK
// ESP-IDF counts a task's stack in bytes, the other ports in words
#ifdef ARCH_ESP32
#define RX_READOUT_STACK 4096
#else
#define RX_READOUT_STACK 512
#endif

bool RadioLibInterface::lockRadioSequence()
{
    // Null before the task exists, and there is nothing to exclude until then
    if (!radioSeqMutex)
        return false;
    return xSemaphoreTakeRecursive(radioSeqMutex, portMAX_DELAY) == pdTRUE;
}

void RadioLibInterface::unlockRadioSequence()
{
    if (radioSeqMutex)
        xSemaphoreGiveRecursive(radioSeqMutex);
}

void RadioLibInterface::startRxReadoutTask()
{
    rxReadoutTaskTried = true;
    // Created in the constructor, so a sequence already in flight is holding it as the task appears
    if (!radioSeqMutex) {
        LOG_ERROR("RX readout task not started, no mutex");
        return;
    }
    // Above the main loop, so a long hold there cannot delay a readout
    UBaseType_t priority = uxTaskPriorityGet(nullptr) + 2;
    if (priority < tskIDLE_PRIORITY + 3)
        priority = tskIDLE_PRIORITY + 3;
    if (priority > configMAX_PRIORITIES - 1)
        priority = configMAX_PRIORITIES - 1;
    // On the main loop's core, so the task preempts the loop as it would on one core: none of the loop's RadioLib calls
    // can fall between the task's.
    TaskHandle_t task = nullptr;
    int core = -1;
#ifdef ARCH_ESP32
    core = xPortGetCoreID();
    if (xTaskCreatePinnedToCore(rxReadoutTaskMain, "RxReadout", RX_READOUT_STACK, this, priority, &task, core) != pdPASS)
        task = nullptr;
#else
    if (xTaskCreate(rxReadoutTaskMain, "RxReadout", RX_READOUT_STACK, this, priority, &task) != pdPASS)
        task = nullptr;
#if defined(ARCH_RP2040) && configUSE_CORE_AFFINITY == 1 && configNUMBER_OF_CORES > 1
    if (task) {
        core = rp2040.cpuid();
        vTaskCoreAffinitySet(task, 1u << core);
    }
#endif
#endif
    rxReadoutTask = task;
    LOG_INFO("RX readout task %s, priority %u (loop %u), core %d", task ? "started" : "not started", (unsigned)priority,
             (unsigned)uxTaskPriorityGet(nullptr), core);
}

/// RX_DONE: wake the readout task and return. The radio is read there, with interrupts enabled, not here.
bool INTERRUPT_ATTR RadioLibInterface::rxDoneFromIsr()
{
    if (!rxReadoutTask)
        return false;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(rxReadoutTask, &woken);
    YIELD_FROM_ISR(woken);
    return true;
}

bool RadioLibInterface::wakeRxReadout()
{
    if (!rxReadoutTask)
        return false;
    // No wait here. This is called from inside driver RX arms, which hold the radio-sequence lock, so waiting for a
    // task that needs that same lock would deadlock. The lock is also what makes waiting unnecessary: the task
    // cannot touch the radio until the caller's sequence ends, and it notifies ISR_RX itself once it has.
    xTaskNotifyGive(rxReadoutTask);
    return true;
}

bool INTERRUPT_ATTR RadioLibInterface::requestRearmFromIsr()
{
    if (!rxReadoutTask)
        return false;
    rxRearmFromTaskPending = true;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(rxReadoutTask, &woken);
    YIELD_FROM_ISR(woken);
    return true;
}

void RadioLibInterface::rxReadoutTaskMain(void *arg)
{
    auto *self = static_cast<RadioLibInterface *>(arg);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (self->rxRearmFromTaskPending) {
            self->rxRearmFromTaskPending = false;
            self->rearmReceiveFromTask();
        }
        self->readOutFromTask();
    }
}

bool RadioLibInterface::notifyReadout()
{
    // One notification slot: a pending TX completion or fragment gap must not be
    // overwritten. Its own onNotify() drains the captured ring at the top.
    const uint32_t pending = pendingNotification();
    if (pending == ISR_TX || pending == NEXT_FRAME)
        return false;
    // Any other pending value (a TX delay, a poll tick, or ISR_RX itself) can be
    // replaced with ISR_RX: that path re-schedules the TX delay, and onNotify's
    // top-level recovery delivers the ring.
    return notify(ISR_RX, true);
}

/// The RadioLib calls handleReceiveInterrupt() and addReceiveMetadata() make, as soon as RX_DONE rises. Each takes the SPI
/// lock for itself; the radio-sequence lock below is what keeps the whole readout out of the radio thread's sequences.
void RadioLibInterface::readOutFromTask()
{
    // Never between the RadioLib calls of a sequence on the radio thread: readData() below clears the chip's IRQ
    // flags, and on SX128x drops it to standby, either of which would break a scan, arm or transmit in flight.
    RadioSequence seq(this);
#if NEXUS_ENABLE_JENWAN
    if (externalRadioOwner)
        return;
#endif
    if (iface->checkIrq(RADIOLIB_IRQ_RX_DONE) != 1) {
        // A CAD handoff's RX that ends without a frame (TIMEOUT, or CRC_ERR / HEADER_ERR on a damaged header) can leave the
        // chip in standby. The radio thread clears the flags and re-arms; cleared here instead, the handoff stays open,
        // the chip deaf, until checkCadHandoffTimeout(). Plain RX leaves HEADER_ERR for checkStaleRxFlags() to judge.
        if (cadHandoffRxEnded() && !notifyReadout()) {
            // The one notification slot already held a TX: that path re-arms RX itself, but nothing there would
            // clear a damaged header's flags, and a latched line raises no edge for the next frame's RX_DONE. So
            // clear them here, as this site did before the handoff end was handed to the radio thread, and leave
            // the open handoff to checkCadHandoffTimeout().
            iface->clearIrq(cadHandoffRxErrorIrqs);
        }
        return; // otherwise an edge for a frame already taken
    }
    const size_t len = iface->getPacketLength();
    const uint8_t head = rxRingHead;
    const uint8_t next = (uint8_t)((head + 1) % rxRingSize);
    if (len > sizeof(rxRing[0].data) || next == rxRingTail) {
        // A length that would overrun the buffer, or the thread has not taken the last 8: the frame is lost. Clear its
        // flags so the next RX_DONE raises a fresh edge.
        clearReadIrqs();
        if (len > sizeof(rxRing[0].data))
            rxReadoutBadLength = rxReadoutBadLength + 1;
        else
            rxReadoutDropped = rxReadoutDropped + 1;
        notifyReadout(); // for the counter line, and the re-arm
        return;
    }
    CapturedFrame &f = rxRing[head];
    f.info.state = iface->readData(f.data, len);
    if (readDataLeftIrqFlags(f.info.state)) {
        // This read came back before RadioLib's own clear, so RX_DONE is still latched for a frame nobody will ever
        // read. Drop it here, while we know that: leaving it would have checkRxDoneIrqFlag() wake this task again for
        // the same dead event, round after round. The radio thread cannot tell - a captured frame's flags are not its
        // to judge - which is why this belongs to the reader.
        clearReadIrqs();
    }
    f.info.snr = iface->getSNR();
    f.info.rssi = rssiAtAntenna(lround(iface->getRSSI()));
    f.info.frequencyError = readFrequencyError();
    f.info.len = (uint16_t)len;
    // Here, not where the radio thread accounts for the frame: by then the chip has been put back in RX - after a
    // resume it never left it - and its packet status describes the frame it is receiving now, not this one.
    f.info.headerInfoValid = readRxHeaderInfo(f.info.rxCR, f.info.hasCRC);
    // Same reasoning applies to which detector matched: readRxTierProtocol()'s live read, called later from
    // handleReceiveInterrupt() on the radio thread, would otherwise classify this frame by whatever the chip is
    // receiving by then instead of what matched it.
    f.info.detectorValid = readRxDetector(f.info.detector);
    rxReadoutFrames = rxReadoutFrames + 1;
    __asm__ __volatile__("" ::: "memory"); // the entry is written before the head that publishes it
    rxRingHead = next;
    notifyReadout();
}

bool RadioLibInterface::takeCapturedFrame(CapturedRxInfo &info)
{
    // The task's counters, logged from this thread whenever a frame was lost
    static uint32_t loggedDropped = 0, loggedBadLength = 0;
    if (rxReadoutDropped != loggedDropped || rxReadoutBadLength != loggedBadLength) {
        loggedDropped = rxReadoutDropped;
        loggedBadLength = rxReadoutBadLength;
        LOG_WARN("RX readout task: %u frames read, %u dropped (ring full), %u bad length", (unsigned)rxReadoutFrames,
                 (unsigned)loggedDropped, (unsigned)loggedBadLength);
    }
    if (rxRingTail == rxRingHead)
        return false;
    __asm__ __volatile__("" ::: "memory"); // read the entry only after seeing the head that published it
    const CapturedFrame &f = rxRing[rxRingTail];
    info = f.info;
    memcpy(&radioBuffer, f.data, info.len);
    __asm__ __volatile__("" ::: "memory"); // and free its slot only after reading it
    rxRingTail = (uint8_t)((rxRingTail + 1) % rxRingSize);
    return true;
}

unsigned RadioLibInterface::deliverCapturedFrames()
{
    unsigned delivered = 0;
    CapturedRxInfo info;
    while (takeCapturedFrame(info)) {
        delivered++;
        handleReceiveInterrupt(&info);
    }
    // A delivered frame ended a CAD handoff's bounded RX, leaving the chip in standby. Nothing else would put it back:
    // ISR_RX sees no terminal IRQ (readData() cleared them) and the handoff wait is already cleared, so the node
    // would stay deaf on every SF until its next TX - typically when a relay's CAD hears another copy of the same
    // packet and the relay is then cancelled as a dupe.
    if (handoffFrameEndedRx) {
        handoffFrameEndedRx = false;
        if (isReceiving && !isSending()) {
            LOG_DEBUG_RADIO("CAD>RX frame ended the handoff RX, re-arming");
            RadioSequence seq(this);
            rearmReceive();
        }
    }
    return delivered;
}
#endif

void RadioLibInterface::checkTxDoneIrqFlag()
{
    if (iface->checkIrq(RADIOLIB_IRQ_TX_DONE)) {
        LOG_WARN("caught missed TX_DONE");
        notify(ISR_TX, true);
    }
}

void RadioLibInterface::configHardwareForSend()
{
    powerMon->setState(meshtastic_PowerMon_State_Lora_TXOn);
}

int16_t RadioLibInterface::launchTransmit(size_t numbytes)
{
    int16_t res = iface->startTransmit((uint8_t *)&radioBuffer, numbytes);
#if !RADIOLIB_SPI_PARANOID
    // Without paranoid SPI nothing reads SetTx's status (LR11x0/LR20x0 report it on the next transfer), so a refused
    // SetTx would wait for a TX_DONE that never comes. Chips without checkStatusCb (SX12xx) have nothing to read.
    if (res == RADIOLIB_ERR_NONE && module.spiConfig.checkStatusCb)
        res = module.spiConfig.checkStatusCb(&module);
#endif
    return res;
}

void RadioLibInterface::setStandby()
{
    // Any handoff is void once the chip leaves RX. Left set, the flag would make the next rearmReceive()
    // a no-op on a standby chip - deaf with no recovery - and the window would re-arm over a live packet.
    if (cadHandedToRx) // standby between the handoff and the re-arm that adopts it: should not happen
        LOG_WARN("CAD>RX void");
    cadHandedToRx = false;
    cadHandoffRxStart = 0;

    // neither sending nor receiving
    powerMon->clearState(meshtastic_PowerMon_State_Lora_RXOn);
    powerMon->clearState(meshtastic_PowerMon_State_Lora_TXOn);
}

// Nexus port (Nexus-28001, 2026-08-16): read NexusModule::syncword_override (vault v40) and
// apply to the subclass syncWord member. Called from RadioInterface::applyModemConfig() at
// boot AND on every LoRa re-config (including the deferred apply triggered by /nexus
// SETSYNCWORD). syncword_override == 0 puts the default back: an earlier override may still be in syncWord.
void RadioLibInterface::applyNexusSyncwordOverride()
{
    if (meshtastic::nexusModule) {
        const uint8_t override = meshtastic::nexusModule->syncword_override;
        syncWord = override ? override : kDefaultSyncWord;
    }
}

/** start an immediate transmit */
bool RadioLibInterface::startSend(meshtastic_MeshPacket *txp)
{
    cadHandoffRxStart = 0; // TX ends any handoff wait; completeSending() re-arms RX itself
    // A peek reaches here with its hold still running; the CAD judged the channel clear and we are about to key up, so
    // the next packet must not wait out the rest of it.
    preambleHoldStart = 0;
    preambleHoldHeaderSeen = false;

    /* NOTE: Minimize the actions before startTransmit() to keep the time between
             channel scan and actual transmit as low as possible to avoid collisions. */
    if (disabled || !config.lora.tx_enabled) {
        LOG_WARN("Drop Tx packet: LoRa Tx disabled");
        // Never reaches completeSending(), so any per-packet radio state has to be released here.
        RadioTxHooks::packetReleased(this, txp);
        packetPool.release(txp);
        // We got here through isChannelActive(), which left the chip in standby for a transmit that is
        // no longer happening. Without this the node stays deaf until something else re-arms it.
        startReceive();
        return false;
    } else {
        configHardwareForSend(); // must be after setStandby

        size_t numbytes = beginSending(txp);

        PROF_DO(prof::markEnd(txp->id, prof::SLOT_TXQ, prof::TX_QUEUE));
        PROF_DO(prof::txStartAt = micros());
        lastTxSf = getSF(); // after the TX hook's SF switch, before it restores the main SF
        lastTxAirtimeMs = getPacketTime(txp);
        lastTxAirtimeId = txp->id;
        int res = startTransmitFrame(numbytes);
        if (res != RADIOLIB_ERR_NONE) {
            LOG_ERROR("startTransmit failed, error=%d", res);
            RECORD_CRITICALERROR(meshtastic_CriticalErrorCode_RADIO_SPI_BUG);

            // This send failed, but make sure to 'complete' it properly
            completeSending();
            powerMon->clearState(meshtastic_PowerMon_State_Lora_TXOn); // Transmitter off now
            startReceive(); // Restart receive mode (because startTransmit failed to put us in xmit mode)
        } else {
            // Must be done AFTER, starting transmit, because startTransmit clears (possibly stale) interrupt pending register
            // bits
            enableInterrupt(isrTxLevel0);
            // unset-sentinel-ok: busyTx/sendingPacket is the armed flag, so 0 is a legal stamp
            lastTxStart = Time::getMillis();
            printPacket("Started Tx", txp);
#ifdef LED_LORA
            digitalWrite(LED_LORA, LED_STATE_ON);
#endif
        }

        return res == RADIOLIB_ERR_NONE;
    }
}

float RadioLibInterface::getInstantaneousRSSI()
{
    return iface->getRSSI();
}
