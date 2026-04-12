#include <omnetpp.h>
#include "inet/common/packet/Packet.h"
#include "inet/common/ModuleAccess.h"
#include "inet/common/INETDefs.h"
#include "inet/linklayer/common/MacAddressTag_m.h"
#include "inet/common/ProtocolTag_m.h"
#include "inet/common/Units.h"
#include "inet/common/packet/chunk/BytesChunk.h"
#include "inet/physicallayer/wireless/common/contract/packetlevel/IRadio.h"
#include "inet/physicallayer/wireless/common/contract/packetlevel/IRadioMedium.h"
#include "inet/linklayer/common/MacAddress_m.h"
#include "inet/physicallayer/wireless/common/base/packetlevel/PhysicalLayerDefs.h"

#include <cmath>
#include <algorithm>
#include <limits>

#include "Ter_Dlk_KiWan.h"
#include "Global/Messages/_20_Data_Link/KiWanMacFrame_m.h"
#include "Global/Messages/_30_Network/Net_CstRoutingTag_m.h"
#include "Global/Messages/_30_Network/DDRARoutingHeader_m.h"
#include "Nodes/_10_Terminal/_40_Application/Ter_App.h"
#include "Nodes/_10_Terminal/_60_Mobility/Ter_Mob.h"
#include "Nodes/_20_Satellite/_60_Mobility/Sat_Mob_SatelliteMobility.h"
#include "Global/Antenna/Mobility/TerminalSatelliteGeometry.h"

namespace mac {

namespace {
constexpr int KIWAN_LORA_SF = 10;
constexpr double KIWAN_LORA_TP = 25.0;
constexpr double KIWAN_LORA_CF_HZ = 868000000.0;
constexpr int KIWAN_LORA_BW_HZ = 125000;
constexpr int KIWAN_LORA_CR = 1;
}

Define_Module(Ter_Dlk_KiWan);

// Initialize the static global packet ID
int Ter_Dlk_KiWan::globalPacketID = 0;

// ==========================================================================
// Lifecycle
// ==========================================================================

Ter_Dlk_KiWan::~Ter_Dlk_KiWan() {
    cancelAndDelete(eventScheduleTransmission);
    for (auto &srv : servers) {
        cancelAndDelete(srv.eventSlotStart);
        cancelAndDelete(srv.eventStartDetection);
        cancelAndDelete(srv.eventDetectionPeriod);
        cancelAndDelete(srv.eventDetectionBatchEnd);
        cancelAndDelete(srv.eventDetectionListenEnd);
        cancelAndDelete(srv.eventTransmitData);
        delete srv.frame;
        srv.frame = nullptr;
    }
}

void Ter_Dlk_KiWan::initialize(int stage) {
    Base_MacProtocol::initialize(stage);

    if (stage == INITSTAGE_LOCAL) {
        cModule *phy = getParentModule()->getParentModule()->getSubmodule("phy");
        if (!phy)
            throw cRuntimeError("PHY module not found! Expected submodule named 'phy'");

        cModule *radioModule = phy->getSubmodule("radio");
        if (!radioModule)
            throw cRuntimeError("Radio submodule not found inside PHY!");

        radio = check_and_cast<IRadio *>(radioModule);
        radioModule->subscribe(IRadio::transmissionStateChangedSignal, this);
        /*
        // ============================
        // 2. Leemos el valor entero que se generó en el .ini
        int randomTP = macModule->par("LoRaTP").intValue();

        // 3. Se lo asignamos al parámetro de la app. OMNeT++ internamente
        // maneja el double y la unidad no generará conflicto aquí.
        par("initialLoRaTP").setDoubleValue(randomTP);
        // ============================
        */


        // ---- Mac parameters ----
        ttwDuration = par("ttwDuration");
        Ntx         = par("Ntx");
        numConcurrentTx = par("numConcurrentTx");
        ttxStart_min = par("ttxStart_min");
        ttxStart_max = par("ttxStart_max");
        ttxIdle_min  = par("ttxIdle_min");
        ttxIdle_max  = par("ttxIdle_max");

        // ---- Satellite detection parameters ----
        satDetectConfigured = par("enableSatDetect");
        enableSatDetect = satDetectConfigured;
        tsdStart_min    = par("tsdStart_min");
        tsdStart_max    = par("tsdStart_max");
        Ndetect         = par("Ndetect");
        NsdSync         = par("NsdSync");
        tsyncIdle       = par("tsyncIdle");
        tsdIdle         = par("tsdIdle");
        satelliteDetectionProbability = par("satelliteDetectionProbability");
        minimumElevation = par("minimumElevation");

        // Listen durations for satellite detection
        detectInitialListen     = par("detectInitialListen");
        detectSuccessExtraMin   = par("detectSuccessExtraMin");
        detectSuccessExtraMax   = par("detectSuccessExtraMax");
        detectMissExtra         = par("detectMissExtra");

        // Localisation / burst mode parameters
        neededLocalisation                      = par("neededLocalisation");
        satDetectMaxSuccessfulWindows           = par("satDetectMaxSuccessfulWindows");
        satDetectTxPerSuccessfulWindow          = par("satDetectTxPerSuccessfulWindow");
        satDetectBurstTxCount                   = par("satDetectBurstTxCount");
        satDetectBurstTxIdleMin                 = par("satDetectBurstTxIdleMin");
        satDetectBurstTxIdleMax                 = par("satDetectBurstTxIdleMax");
        satDetectCloseWindowAfterWindowTxDone   = par("satDetectCloseWindowAfterWindowTxDone");

        // ---- Sat-detect fallback policy ----
        enableSatDetectFallback          = par("enableSatDetectFallback");
        fallbackWindowSize               = std::max(1, (int)par("fallbackWindowSize"));
        fallbackTargetRatio              = par("fallbackTargetRatio");
        fallbackDisableMarginPercent     = par("fallbackDisableMarginPercent");
        fallbackEnableMarginPercent      = par("fallbackEnableMarginPercent");
        fallbackBackoffMaxLevel          = std::max(0, (int)par("fallbackBackoffMaxLevel"));
        fallbackBackoffFailuresToIncrease = std::max(1, (int)par("fallbackBackoffFailuresToIncrease"));
        fallbackBackoffBaseWaitSlots     = std::max(0, (int)par("fallbackBackoffBaseWaitSlots"));
        fallbackTargetRatio              = std::min(1.0, std::max(0.0, fallbackTargetRatio));
        fallbackDisableMarginPercent     = std::max(0.0, fallbackDisableMarginPercent);
        fallbackRecentSuccessCount       = 0;
        fallbackRecentDetectionResults.clear();
        fallbackBackoffLevel             = 0;
        fallbackBackoffWaitSlotsRemaining = 0;
        fallbackBackoffConsecutiveFailures = 0;
        maxFallbackBackoffLevelReached   = 0;

        // ---- Computed timing ----
        slotDuration  = ttwDuration / Ntx;
        serverOffset  = slotDuration / numConcurrentTx;

        // ---- Grid state ----
        gridBaseTime     = SimTime::ZERO;
        activeServerCount = 0;

        // ---- Create per-server state and self-messages ----
        servers.resize(numConcurrentTx);
        for (int i = 0; i < numConcurrentTx; i++) {
            auto &srv = servers[i];
            srv.serverIndex = i;
            srv.state       = SERVER_FREE;
            srv.frame       = nullptr;

            std::string suffix = std::to_string(i);
            srv.eventSlotStart          = new cMessage(("SlotStart_" + suffix).c_str());
            srv.eventStartDetection     = new cMessage(("StartDetection_" + suffix).c_str());
            srv.eventDetectionPeriod    = new cMessage(("DetectionPeriod_" + suffix).c_str());
            srv.eventDetectionBatchEnd  = new cMessage(("DetectionBatchEnd_" + suffix).c_str());
            srv.eventDetectionListenEnd = new cMessage(("DetectionListenEnd_" + suffix).c_str());
            srv.eventTransmitData       = new cMessage(("TransmitData_" + suffix).c_str());
        }

        // ---- Statistics ----
        numTransmissions     = 0;
        numMessagesSent      = 0;
        numDetectionAttempts = 0;
        numSuccessfulDetections = 0;
        numFallbackDisableSwitches = 0;
        numFallbackEnableSwitches = 0;

        // ---- MAC address ----
        const char *addressString = par("address");
        if (!strcmp(addressString, "auto")) {
            address = MacAddress::generateAutoAddress();
            par("address").setStringValue(address.str().c_str());
        } else {
            address.setAddress(addressString);
        }

        txQueue = check_and_cast<queueing::IPacketQueue *>(getSubmodule("queue"));
    }
    else if (stage == INITSTAGE_LINK_LAYER) {
        this->radio->setRadioMode(IRadio::RADIO_MODE_SLEEP);
    }
}

void Ter_Dlk_KiWan::finish() {
    recordScalar("transmittedRepetitions", numTransmissions);
    recordScalar("transmittedMessages",    numMessagesSent);
    recordScalar("detectionAttempts",      numDetectionAttempts);
    recordScalar("successfulDetections",   numSuccessfulDetections);
    recordScalar("fallbackDisableSwitches", numFallbackDisableSwitches);
    recordScalar("fallbackEnableSwitches",  numFallbackEnableSwitches);
    recordScalar("fallbackBackoffLevelFinal", fallbackBackoffLevel);
    recordScalar("fallbackBackoffLevelMax", maxFallbackBackoffLevelReached);
}

// ==========================================================================
// Message routing
// ==========================================================================

void Ter_Dlk_KiWan::handleSelfMessage(cMessage *msg) {
    // Route to the owning server by matching message pointers
    for (auto &srv : servers) {
        if (msg == srv.eventSlotStart)          { handleSlotStart(srv);                  return; }
        if (msg == srv.eventStartDetection)     { startDetectionBatchForServer(srv);     return; }
        if (msg == srv.eventDetectionPeriod)    { performDetectionForServer(srv);        return; }
        if (msg == srv.eventDetectionListenEnd) { handleDetectionListenEndForServer(srv);return; }
        if (msg == srv.eventDetectionBatchEnd)  { handleDetectionBatchEndForServer(srv); return; }
        if (msg == srv.eventTransmitData)       { sendDataForServer(srv);                return; }
    }

    if (msg == eventScheduleTransmission) {
        tryAssignQueuedPackets();
        return;
    }

    EV_WARN << "Unknown self-message: " << msg->getName() << endl;
    delete msg;
}

void Ter_Dlk_KiWan::handleUpperMessage(cMessage *msg) {
    auto pkt = check_and_cast<Packet *>(msg);
    pkt->addTagIfAbsent<PacketProtocolTag>()->setProtocol(&Protocol::apskPhy);
    auto pktEncap = encapsulate(pkt);
    txQueue->enqueuePacket(pktEncap);

    EV << "Node " << address << " at time " << simTime()
       << ": received packet from upper layer, queue size=" << txQueue->getNumPackets() << endl;

    // Defer queue processing so packets arriving at the same simulation
    // instant as a just-finished transmission cannot start immediately.
    if (!eventScheduleTransmission->isScheduled()) {
        scheduleAt(simTime() + 1.0, eventScheduleTransmission);
    }
}

void Ter_Dlk_KiWan::handleLowerMessage(cMessage *msg) {
    // No downlink messages expected for now
}

// ==========================================================================
// Server management
// ==========================================================================

void Ter_Dlk_KiWan::tryAssignQueuedPackets() {
    while (txQueue->getNumPackets() > 0) {
        // Find first free server
        TxServer *freeServer = nullptr;
        for (auto &srv : servers) {
            if (srv.isFree()) {
                freeServer = &srv;
                break;
            }
        }
        if (!freeServer) break; // All servers busy, packets stay queued

        auto pkt = check_and_cast<Packet *>(txQueue->dequeuePacket());
        assignPacketToServer(*freeServer, pkt);
    }
}

void Ter_Dlk_KiWan::assignPacketToServer(TxServer &server, Packet *pkt) {
    server.frame  = pkt;
    server.state  = SERVER_SLOT_WAIT;
    server.repetitionsCompleted   = 0;
    server.successfulDetections   = 0;
    server.forceStop              = false;
    server.currentPacketRepetition = 0;
    server.currentSlotTxCount     = 0;
    server.currentSlotTxTarget    = 0;

    // Reset detection state
    server.currentDetectCount = 0;
    server.currentSyncCount   = 0;
    server.satelliteDetected  = false;

    activeServerCount++;
    numMessagesSent++;

    // Reset the slot grid when this is the first active server
    if (activeServerCount == 1) {
        gridBaseTime = simTime();
    }

    // Compute and schedule the first slot
    simtime_t firstSlot = computeNextSlotTime(server);
    server.slotBaseTime = firstSlot;

    EV << "Node " << address << " at time " << simTime()
       << ": assigned packet to server " << server.serverIndex
       << ", first slot at " << firstSlot
       << " (slotDuration=" << slotDuration << "s, serverOffset=" << serverOffset << "s)" << endl;

    scheduleAt(firstSlot, server.eventSlotStart);
}

void Ter_Dlk_KiWan::finishServer(TxServer &server) {
    cancelEvent(server.eventSlotStart);
    cancelEvent(server.eventStartDetection);
    cancelEvent(server.eventDetectionPeriod);
    cancelEvent(server.eventDetectionBatchEnd);
    cancelEvent(server.eventDetectionListenEnd);
    cancelEvent(server.eventTransmitData);

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex << " finished"
       << " (repetitions=" << server.repetitionsCompleted
       << ", successfulDetections=" << server.successfulDetections << ")" << endl;

    delete server.frame;
    server.frame = nullptr;
    server.state = SERVER_FREE;
    activeServerCount--;

    // Defer reassignment by one second so a newly assigned packet
    // cannot start in the same simulation instant as the last transmission.
    if (!eventScheduleTransmission->isScheduled()) {
        scheduleAt(simTime() + 1.0, eventScheduleTransmission);
    }
}

simtime_t Ter_Dlk_KiWan::computeNextSlotTime(TxServer &server) {
    simtime_t baseForServer = gridBaseTime + server.serverIndex * serverOffset;
    if (simTime() <= baseForServer)
        return baseForServer;

    // Find the smallest k such that baseForServer + k * slotDuration >= simTime()
    double elapsed = (simTime() - baseForServer).dbl();
    int k = (int)std::ceil(elapsed / slotDuration);
    return baseForServer + k * slotDuration;
}

void Ter_Dlk_KiWan::scheduleNextSlot(TxServer &server) {
    if (server.repetitionsCompleted >= Ntx || server.forceStop) {
        finishServer(server);
        return;
    }

    // Schedule next slot relative to the first slot assigned to this server
    simtime_t nextSlot = server.slotBaseTime + server.repetitionsCompleted * slotDuration;

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex << " next slot at " << nextSlot
       << " (repetition " << server.repetitionsCompleted << "/" << Ntx << ")" << endl;

    scheduleAt(nextSlot, server.eventSlotStart);
}

// ==========================================================================
// Slot handling
// ==========================================================================

void Ter_Dlk_KiWan::handleSlotStart(TxServer &server) {
    server.repetitionsCompleted++;

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " slot #" << server.repetitionsCompleted << "/" << Ntx << " started" << endl;

    // While fallback keeps sat-detect disabled, run a light probe attempt so
    // the rolling window can recover and re-enable sat-detect when conditions improve.
    if (!enableSatDetect && satDetectConfigured && enableSatDetectFallback) {
        bool probeAttempted = false;
        bool probeSuccess = runFallbackProbeAttempt(probeAttempted);
        if (probeAttempted)
            updateSatDetectFallback(probeSuccess);
    }

    if (enableSatDetect) {
        server.state = SERVER_DETECTING;
        startDetectionForServer(server);
    } else {
        server.state = SERVER_TRANSMITTING;
        startTransmissionsInSlot(server, false);
    }
}

// ==========================================================================
// Transmission within a slot
// ==========================================================================

void Ter_Dlk_KiWan::startTransmissionsInSlot(TxServer &server, bool useSatDetectPolicy) {
    server.currentSlotTxCount = 0;
    server.currentSlotUsesSatDetectPolicy = useSatDetectPolicy;

    if (server.currentSlotUsesSatDetectPolicy) {
        if (neededLocalisation) {
            // Localisation mode: check if we already reached the target
            if (server.successfulDetections > satDetectMaxSuccessfulWindows) {
                EV << "Node " << address << " at time " << simTime()
                   << ": server " << server.serverIndex
                   << " localisation target already reached ("
                   << server.successfulDetections << "), stopping" << endl;
                server.forceStop = true;
                server.state = SERVER_SLOT_WAIT;
                scheduleNextSlot(server); // will call finishServer
                return;
            }

            server.currentSlotTxTarget = std::max(1, satDetectTxPerSuccessfulWindow);
            server.successfulDetections++;

            if (server.successfulDetections >= satDetectMaxSuccessfulWindows) {
                server.forceStop = true;
            }
        } else {
            // Burst mode: send burst then stop all remaining slots
            server.currentSlotTxTarget = std::max(1, satDetectBurstTxCount);
            server.forceStop = true;
        }
    } else {
        // No detection: one tx per slot
        server.currentSlotTxTarget = 1;
    }

    // Random delay before first transmission in the slot
    double txStartDelay = uniform(ttxStart_min, ttxStart_max);

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " scheduling tx in slot (target=" << server.currentSlotTxTarget
       << ", delay=" << txStartDelay << "s)" << endl;

    scheduleAt(simTime() + txStartDelay, server.eventTransmitData);
}

void Ter_Dlk_KiWan::sendDataForServer(TxServer &server) {
    if (server.currentSlotTxCount >= server.currentSlotTxTarget) {
        // All transmissions in this slot done
        server.state = SERVER_SLOT_WAIT;
        scheduleNextSlot(server);
        return;
    }

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " sending tx #" << (server.currentSlotTxCount + 1)
       << "/" << server.currentSlotTxTarget
       << " in slot #" << server.repetitionsCompleted << endl;

    this->radio->setRadioMode(IRadio::RADIO_MODE_TRANSMITTER);

    // Build a fresh packet copy for this transmission
    auto frameCopy = new Packet(server.frame->getName());
    const auto& origFrame = server.frame->peekAtFront<KiWanFrame>();
    auto newFrame = makeShared<KiWanFrame>(*origFrame);

    server.currentPacketRepetition++;
    newFrame->setRepetition(server.currentPacketRepetition);
    newFrame->setSentAt(simTime().dbl());

    frameCopy->insertAtFront(newFrame);

    // Copy payload (everything after the MAC header)
    auto payloadLength = server.frame->getDataLength() - origFrame->getChunkLength();
    if (payloadLength > b(0)) {
        auto payload = server.frame->peekDataAt(origFrame->getChunkLength(), payloadLength);
        frameCopy->insertAtBack(payload);
    }
    frameCopy->copyTags(*server.frame);

    EV << "Ter_Dlk_KiWan::sendDataForServer server=" << server.serverIndex
       << " id=" << newFrame->getId() << " rep=" << newFrame->getRepetition() << endl;

    sendDown(frameCopy);

    numTransmissions++;
    server.currentSlotTxCount++;

    // Schedule next tx in this slot, or finish slot
    if (server.currentSlotTxCount < server.currentSlotTxTarget) {
        double txIdleDelay;
        if (server.currentSlotUsesSatDetectPolicy && !neededLocalisation) {
            txIdleDelay = uniform(satDetectBurstTxIdleMin, satDetectBurstTxIdleMax);
        } else {
            txIdleDelay = uniform(ttxIdle_min, ttxIdle_max);
        }
        scheduleAt(simTime() + txIdleDelay, server.eventTransmitData);
    } else {
        // Slot tx complete
        server.state = SERVER_SLOT_WAIT;
        scheduleNextSlot(server);
    }
}

// ==========================================================================
// Satellite detection (per server)
// ==========================================================================

void Ter_Dlk_KiWan::startDetectionForServer(TxServer &server) {
    if (!shouldRunSatDetectAttempt()) {
        EV << "Node " << address << " at time " << simTime()
           << ": server " << server.serverIndex
           << " sat-detect backoff active (level=" << fallbackBackoffLevel
           << "), skipping sat-detect in this slot" << endl;
        server.state = SERVER_TRANSMITTING;
        startTransmissionsInSlot(server, false);
        return;
    }

    server.currentDetectCount = 0;
    server.satelliteDetected  = false;

    double tsdStart = uniform(tsdStart_min, tsdStart_max);
    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " scheduling first detection batch after " << tsdStart << "s" << endl;
    scheduleAt(simTime() + tsdStart, server.eventStartDetection);
}

void Ter_Dlk_KiWan::startDetectionBatchForServer(TxServer &server) {
    if (server.currentDetectCount < Ndetect && !server.satelliteDetected) {
        EV << "Node " << address << " at time " << simTime()
           << ": server " << server.serverIndex
           << " starting detection batch #" << (server.currentDetectCount + 1)
           << "/" << Ndetect << endl;
        server.currentSyncCount = 0;
        server.currentDetectCount++;
        scheduleAt(simTime(), server.eventDetectionPeriod);
    } else {
        if (server.satelliteDetected) {
            server.state = SERVER_TRANSMITTING;
            startTransmissionsInSlot(server, true);
        } else {
            // All batches exhausted without detection — skip this slot
            EV << "Node " << address << " at time " << simTime()
               << ": server " << server.serverIndex
               << " all detection batches failed, skipping slot" << endl;
            server.state = SERVER_SLOT_WAIT;
            scheduleNextSlot(server);
        }
    }
}

void Ter_Dlk_KiWan::performDetectionForServer(TxServer &server) {
    if (server.currentSyncCount >= NsdSync || server.satelliteDetected)
        return;

    numDetectionAttempts++;

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " detection #" << (server.currentSyncCount + 1)
       << " in batch #" << server.currentDetectCount << endl;

    this->radio->setRadioMode(IRadio::RADIO_MODE_RECEIVER);

    bool satelliteInView = isSatelliteInView();

    server.pendingSatelliteInView   = satelliteInView;
    server.pendingDetectionSuccess  = false;
    server.pendingExtraListen       = 0.0;
    server.pendingTotalListen       = detectInitialListen;
    server.pendingRandValue         = 0.0;

    if (satelliteInView) {
        double randValue = uniform(0.0, 1.0);
        server.pendingRandValue = randValue;
        if (randValue < satelliteDetectionProbability) {
            server.pendingDetectionSuccess = true;
            server.pendingExtraListen = uniform(detectSuccessExtraMin, detectSuccessExtraMax);
        } else {
            server.pendingExtraListen = detectMissExtra;
        }
        server.pendingTotalListen = detectInitialListen + server.pendingExtraListen;
    } else {
        server.pendingTotalListen = detectInitialListen + detectMissExtra;
    }

    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " listen for " << server.pendingTotalListen << "s"
       << " (inView=" << server.pendingSatelliteInView
       << ", rand=" << server.pendingRandValue
       << ", success=" << server.pendingDetectionSuccess << ")" << endl;

    server.currentSyncCount++;
    scheduleAt(simTime() + server.pendingTotalListen, server.eventDetectionListenEnd);
}

void Ter_Dlk_KiWan::handleDetectionListenEndForServer(TxServer &server) {
    this->radio->setRadioMode(IRadio::RADIO_MODE_SLEEP);

    const bool detectionSuccess = server.pendingSatelliteInView && server.pendingDetectionSuccess;
    updateSatDetectBackoff(detectionSuccess);
    updateSatDetectFallback(detectionSuccess);

    if (detectionSuccess) {
        server.satelliteDetected = true;
        numSuccessfulDetections++;

        EV << "Node " << address << " at time " << simTime()
           << ": server " << server.serverIndex << " satellite DETECTED" << endl;

        cancelEvent(server.eventDetectionPeriod);
        cancelEvent(server.eventDetectionBatchEnd);

        server.state = SERVER_TRANSMITTING;
        startTransmissionsInSlot(server, true);
        return;
    }

    if (server.pendingSatelliteInView) {
        EV << "Node " << address << " at time " << simTime()
           << ": server " << server.serverIndex
           << " satellite in view but not detected (prob=" << satelliteDetectionProbability
           << ", rand=" << server.pendingRandValue << ")" << endl;
    } else {
        EV << "Node " << address << " at time " << simTime()
           << ": server " << server.serverIndex
           << " no satellite in view (elev < " << minimumElevation << " deg)" << endl;
    }

    // Schedule next detection period in this batch, or end batch
    if (server.currentSyncCount < NsdSync) {
        scheduleAt(simTime() + tsyncIdle, server.eventDetectionPeriod);
    } else {
        handleDetectionBatchEndForServer(server);
    }
}

bool Ter_Dlk_KiWan::runFallbackProbeAttempt(bool& probeAttempted)
{
    probeAttempted = false;

    if (!shouldRunSatDetectAttempt())
        return false;

    probeAttempted = true;
    numDetectionAttempts++;
    bool satelliteInView = isSatelliteInView();
    if (!satelliteInView) {
        updateSatDetectBackoff(false);
        return false;
    }

    double randValue = uniform(0.0, 1.0);
    bool detected = randValue < satelliteDetectionProbability;
    updateSatDetectBackoff(detected);
    return detected;
}

bool Ter_Dlk_KiWan::shouldRunSatDetectAttempt()
{
    if (!enableSatDetectFallback || !satDetectConfigured)
        return true;

    if (fallbackBackoffWaitSlotsRemaining > 0) {
        fallbackBackoffWaitSlotsRemaining--;
        return false;
    }

    return true;
}

int Ter_Dlk_KiWan::computeFallbackBackoffWaitSlots() const
{
    if (fallbackBackoffBaseWaitSlots <= 0 || fallbackBackoffLevel <= 0)
        return 0;

    int clampedLevel = std::min(fallbackBackoffLevel, 30);
    long long factor = (1LL << clampedLevel) - 1LL;
    long long slots = factor * (long long)fallbackBackoffBaseWaitSlots;
    long long maxInt = std::numeric_limits<int>::max();
    if (slots > maxInt)
        return (int)maxInt;
    return (int)slots;
}

void Ter_Dlk_KiWan::updateSatDetectBackoff(bool detectionSuccess)
{
    if (!enableSatDetectFallback || !satDetectConfigured)
        return;

    if (detectionSuccess) {
        fallbackBackoffConsecutiveFailures = 0;
        if (fallbackBackoffLevel > 0)
            fallbackBackoffLevel--;
    }
    else {
        fallbackBackoffConsecutiveFailures++;
        if (fallbackBackoffConsecutiveFailures >= fallbackBackoffFailuresToIncrease) {
            fallbackBackoffConsecutiveFailures = 0;
            if (fallbackBackoffLevel < fallbackBackoffMaxLevel)
                fallbackBackoffLevel++;
        }
    }

    maxFallbackBackoffLevelReached = std::max(maxFallbackBackoffLevelReached, fallbackBackoffLevel);
    fallbackBackoffWaitSlotsRemaining = computeFallbackBackoffWaitSlots();

    EV << "Ter_Dlk_KiWan backoff: result=" << (detectionSuccess ? "success" : "failure")
       << ", level=" << fallbackBackoffLevel
       << ", waitSlots=" << fallbackBackoffWaitSlotsRemaining
       << ", failStreak=" << fallbackBackoffConsecutiveFailures << endl;
}

void Ter_Dlk_KiWan::updateSatDetectFallback(bool detectionSuccess)
{
    if (!enableSatDetectFallback || !satDetectConfigured)
        return;

    fallbackRecentDetectionResults.push_back(detectionSuccess);
    if (detectionSuccess)
        fallbackRecentSuccessCount++;

    while ((int)fallbackRecentDetectionResults.size() > fallbackWindowSize) {
        bool oldest = fallbackRecentDetectionResults.front();
        fallbackRecentDetectionResults.pop_front();
        if (oldest)
            fallbackRecentSuccessCount--;
    }

    if ((int)fallbackRecentDetectionResults.size() < fallbackWindowSize)
        return;

    const double successRatio = (double)fallbackRecentSuccessCount / (double)fallbackWindowSize;
    const double disableThreshold = fallbackTargetRatio * (1.0 - fallbackDisableMarginPercent / 100.0);
    const double enableThreshold = fallbackTargetRatio * (1.0 + fallbackEnableMarginPercent / 100.0);

    if (enableSatDetect && successRatio < disableThreshold) {
        enableSatDetect = false;
        numFallbackDisableSwitches++;
        EV << "Ter_Dlk_KiWan fallback: disabling sat-detect, successRatio="
           << successRatio << " < disableThreshold =" << disableThreshold << endl;
    }
    else if (!enableSatDetect && successRatio > enableThreshold) {
        enableSatDetect = true;
        numFallbackEnableSwitches++;
        EV << "Ter_Dlk_KiWan fallback: enabling sat-detect, successRatio="
           << successRatio << " > enableThreshold =" << enableThreshold << endl;
    }
}

void Ter_Dlk_KiWan::handleDetectionBatchEndForServer(TxServer &server) {
    EV << "Node " << address << " at time " << simTime()
       << ": server " << server.serverIndex
       << " detection batch #" << server.currentDetectCount << " completed" << endl;

    this->radio->setRadioMode(IRadio::RADIO_MODE_SLEEP);

    if (server.satelliteDetected) {
        server.state = SERVER_TRANSMITTING;
        startTransmissionsInSlot(server, true);
    } else if (server.currentDetectCount < Ndetect) {
        // More batches to try
        scheduleAt(simTime() + tsdIdle, server.eventStartDetection);
    } else {
        // All batches failed — skip slot
        EV << "Node " << address << " at time " << simTime()
           << ": server " << server.serverIndex
           << " all batches failed, skipping slot" << endl;
        server.state = SERVER_SLOT_WAIT;
        scheduleNextSlot(server);
    }
}

// ==========================================================================
// Satellite visibility check (shared across servers)
// ==========================================================================

bool Ter_Dlk_KiWan::isSatelliteInView() {
    // Get terminal's mobility
    cModule *terminalNode = getParentModule()->getParentModule();
    cModule *mobilityModule = terminalNode->getSubmodule("mob");
    if (!mobilityModule) {
        EV_WARN << "No mobility module found for terminal" << endl;
        return false;
    }

    auto terminalMobility = dynamic_cast<mobility::Ter_Mob *>(mobilityModule);
    if (!terminalMobility) {
        EV_WARN << "Mobility module is not Ter_Mob type" << endl;
        return false;
    }

    double terminalLatDeg = terminalMobility->getLatitude();
    double terminalLonDeg = terminalMobility->getLongitude();
    double terminalAltKm  = terminalMobility->getCurrentPosition().z / 1000.0;

    // Get the radio medium to access all radios
    cModule *networkModule = getSimulation()->getSystemModule();
    cModule *mediumModule  = nullptr;

    for (cModule::SubmoduleIterator it(networkModule); !it.end(); ++it) {
        cModule *submodule = *it;
        if (strstr(submodule->getFullName(), "medium") != nullptr ||
            strstr(submodule->getNedTypeName(), "Medium") != nullptr) {
            mediumModule = submodule;
            break;
        }
    }

    if (!mediumModule) {
        EV_WARN << "Could not find radio medium module" << endl;
        return false;
    }

    auto radioMedium = dynamic_cast<IRadioMedium *>(mediumModule);
    if (!radioMedium) {
        EV_WARN << "Medium module is not IRadioMedium type" << endl;
        return false;
    }

    const ICommunicationCache *communicationCache = radioMedium->getCommunicationCache();
    if (!communicationCache) {
        EV_WARN << "Radio medium has no communication cache" << endl;
        return false;
    }

    bool satelliteInView = false;
    communicationCache->mapRadios([&] (const IRadio *radio) {
        if (satelliteInView || radio == nullptr)
            return;

        const IMobility *mobility = radio->getAntenna()->getMobility();
        auto satMobility = dynamic_cast<const mobility::Sat_Mob_SatelliteMobility *>(mobility);
        if (!satMobility)
            return;

        double satelliteLatDeg = satMobility->getLatitude();
        double satelliteLonDeg = satMobility->getLongitude();
        double satelliteAltKm  = satMobility->getAltitude();

        auto angles = antenna::mobility::computeTerminalSatelliteElevationAzimuth(
                terminalLatDeg, terminalLonDeg, terminalAltKm,
                satelliteLatDeg, satelliteLonDeg, satelliteAltKm);
        const double elevationDeg = angles.elevationDeg;

        if (elevationDeg >= minimumElevation) {
            EV << "Satellite in view with elevation " << elevationDeg
               << " >= " << minimumElevation << " degrees" << endl;
            satelliteInView = true;
        }
    });

    return satelliteInView;
}

// ==========================================================================
// Frame encapsulation
// ==========================================================================

Packet *Ter_Dlk_KiWan::encapsulate(Packet *msg) {
    auto frame = makeShared<KiWanFrame>();
    frame->setKind(UL_DATA);
    frame->setId(globalPacketID);
    frame->setReceiverAddress(MacAddress::BROADCAST_ADDRESS);
    frame->setTransmitterAddress(this->getAddress());
    frame->setLoRaSF(KIWAN_LORA_SF);
    frame->setLoRaTP(KIWAN_LORA_TP);
    frame->setLoRaCR(KIWAN_LORA_CR);
    frame->setLoRaBW(inet::units::values::Hz(KIWAN_LORA_BW_HZ));
    frame->setLoRaCF(inet::units::values::Hz(KIWAN_LORA_CF_HZ));
    frame->setSrcId(this->getId());
    frame->setQueuedAt(simTime().dbl());
    frame->setChunkLength(b(128));
    msg->insertAtFront(frame);

    globalPacketID++;
    return msg;
}

// ==========================================================================
// Radio signal handling & utilities
// ==========================================================================

void Ter_Dlk_KiWan::receiveSignal(cComponent *source, simsignal_t signalID, intval_t value, cObject *details)
{
    Enter_Method_Silent();
    if (signalID == IRadio::transmissionStateChangedSignal) {
        IRadio::TransmissionState newState = (IRadio::TransmissionState)value;
        if (transmissionState == IRadio::TRANSMISSION_STATE_TRANSMITTING &&
            newState == IRadio::TRANSMISSION_STATE_IDLE) {
            this->radio->setRadioMode(IRadio::RADIO_MODE_SLEEP);
        }
        transmissionState = newState;
    }
}

void Ter_Dlk_KiWan::sendDown(cMessage *message) {
    send(message, "lowerLayerOut");
}

MacAddress Ter_Dlk_KiWan::getAddress() {
    return address;
}

} // namespace mac
