#ifndef Ter_Dlk_KiWan_H
#define Ter_Dlk_KiWan_H

#include <omnetpp.h>
#include <vector>
#include <deque>
#include "Global/Base/_20_Data_Link/Base_MacProtocol.h"
#include "Global/Messages/_20_Data_Link/KiWanMacFrame_m.h"
#include "Nodes/_10_Terminal/_10_Physical/Ter_Phy_LoRaRadio.h"
#include "inet/linklayer/common/MacAddress.h"
#include "inet/common/ModuleAccess.h"
#include "inet/physicallayer/wireless/common/contract/packetlevel/IRadio.h"
#include "inet/linklayer/contract/IMacProtocol.h"
#include "inet/queueing/contract/IPacketQueue.h"
#include "inet/common/Protocol.h"
#include "Nodes/_10_Terminal/_60_Mobility/Ter_Mob.h"
#include "Nodes/_20_Satellite/_60_Mobility/Sat_Mob_SatelliteMobility.h"
#include "Global/Utilities/libnorad/cEcef.h"

using namespace omnetpp;
using namespace inet;

namespace mac {

class Ter_Dlk_KiWan : public Base_MacProtocol {
    public:

        // Per-server state for concurrent transmissions
        enum ServerState {
            SERVER_FREE,        // No packet assigned
            SERVER_SLOT_WAIT,   // Waiting for next slot time
            SERVER_DETECTING,   // Performing satellite detection
            SERVER_TRANSMITTING // Sending data
        };

        struct TxServer {
            int serverIndex = 0;
            ServerState state = SERVER_FREE;
            Packet *frame = nullptr;

            int repetitionsCompleted = 0;    // How many slots have been processed
            simtime_t slotBaseTime = SimTime::ZERO; // Time of the first slot assigned to this server
            int successfulDetections = 0;    // For localisation mode counting
            bool forceStop = false;          // Stop after current slot (burst / max reached)
            int currentPacketRepetition = 0; // Repetition counter for frame header

            // Per-slot detection state
            int currentDetectCount = 0;
            int currentSyncCount = 0;
            bool satelliteDetected = false;
            bool pendingSatelliteInView = false;
            bool pendingDetectionSuccess = false;
            double pendingExtraListen = 0.0;
            double pendingTotalListen = 0.0;
            double pendingRandValue = 0.0;

            // Per-slot tx state
            int currentSlotTxCount = 0;
            int currentSlotTxTarget = 0;
            bool currentSlotUsesSatDetectPolicy = false;

            // Self-messages for this server
            cMessage *eventSlotStart = nullptr;
            cMessage *eventStartDetection = nullptr;
            cMessage *eventDetectionPeriod = nullptr;
            cMessage *eventDetectionBatchEnd = nullptr;
            cMessage *eventDetectionListenEnd = nullptr;
            cMessage *eventTransmitData = nullptr;

            bool isFree() const { return state == SERVER_FREE; }
        };

        virtual ~Ter_Dlk_KiWan();
        virtual void initialize(int stage) override;
        virtual void finish() override;

        virtual void handleSelfMessage(cMessage *msg) override;
        virtual void handleUpperMessage(cMessage *msg) override;
        virtual void handleLowerMessage(cMessage *msg) override;
        virtual void sendDown(cMessage *msg) override;
        MacAddress getAddress() override;

    protected:
        // Mac parameters
        double ttwDuration;      // Total window duration per packet (e.g. 5400s = 1.5h)
        int Ntx;                 // Number of repetition slots per packet
        int numConcurrentTx;     // Number of concurrent "servers"
        double ttxStart_min;     // Min random delay before tx in a slot
        double ttxStart_max;     // Max random delay before tx in a slot
        double ttxIdle_min;      // Min idle between tx within a slot (multi-tx)
        double ttxIdle_max;      // Max idle between tx within a slot (multi-tx)

        // Satellite detection parameters
        bool enableSatDetect;
        bool satDetectConfigured;
        double tsdStart_min;
        double tsdStart_max;
        int Ndetect;
        int NsdSync;
        double tsyncIdle;
        double tsdIdle;
        double satelliteDetectionProbability;
        double minimumElevation;

        // Satellite detection listen timings
        double detectInitialListen;
        double detectSuccessExtraMin;
        double detectSuccessExtraMax;
        double detectMissExtra;

        // Satellite detection transmission policy
        bool neededLocalisation;
        int satDetectMaxSuccessfulWindows;
        int satDetectTxPerSuccessfulWindow;
        int satDetectBurstTxCount;
        double satDetectBurstTxIdleMin;
        double satDetectBurstTxIdleMax;
        bool satDetectCloseWindowAfterWindowTxDone;

        // Fallback policy for automatic sat-detect to blind mode switching
        bool enableSatDetectFallback;
        int fallbackWindowSize;
        double fallbackTargetRatio;
        double fallbackDisableMarginPercent;
        double fallbackEnableMarginPercent;

        // Exponential backoff policy for sat-detect retries
        int fallbackBackoffMaxLevel;
        int fallbackBackoffFailuresToIncrease;
        int fallbackBackoffBaseWaitSlots;

        MacAddress address;

        inet::physicallayer::IRadio *radio = nullptr;
        IRadio::TransmissionState transmissionState = IRadio::TRANSMISSION_STATE_UNDEFINED;

        // Computed timing
        double slotDuration;     // ttwDuration / Ntx
        double serverOffset;     // slotDuration / numConcurrentTx

        // Grid timing
        simtime_t gridBaseTime;  // Base time for the slot grid
        int activeServerCount;   // Number of servers with assigned packets

        // Server array
        std::vector<TxServer> servers;

        // Deferred queue processing
        cMessage *eventScheduleTransmission = new cMessage("Schedule_Transmission");

        // Server management
        virtual void tryAssignQueuedPackets();
        virtual void assignPacketToServer(TxServer &server, Packet *pkt);
        virtual void finishServer(TxServer &server);
        virtual simtime_t computeNextSlotTime(TxServer &server);
        virtual void scheduleNextSlot(TxServer &server);

        // Slot handling
        virtual void handleSlotStart(TxServer &server);

        // Transmission
        virtual void startTransmissionsInSlot(TxServer &server, bool useSatDetectPolicy);
        virtual void sendDataForServer(TxServer &server);

        // Satellite detection
        virtual void startDetectionForServer(TxServer &server);
        virtual void startDetectionBatchForServer(TxServer &server);
        virtual void performDetectionForServer(TxServer &server);
        virtual void handleDetectionListenEndForServer(TxServer &server);
        virtual void handleDetectionBatchEndForServer(TxServer &server);
        virtual bool isSatelliteInView();
        virtual bool runFallbackProbeAttempt(bool& probeAttempted);
        virtual void updateSatDetectFallback(bool detectionSuccess);
        virtual bool shouldRunSatDetectAttempt();
        virtual int computeFallbackBackoffWaitSlots() const;
        virtual void updateSatDetectBackoff(bool detectionSuccess);

        virtual Packet *encapsulate(Packet *msg);

        virtual void receiveSignal(cComponent *source, simsignal_t signalID, intval_t value, cObject *details) override;

    private:
        static int globalPacketID;

        // Statistics
        int numTransmissions = 0;
        int numMessagesSent = 0;
        int numDetectionAttempts = 0;
        int numSuccessfulDetections = 0;
        int numFallbackDisableSwitches = 0;
        int numFallbackEnableSwitches = 0;

        std::deque<bool> fallbackRecentDetectionResults;
        int fallbackRecentSuccessCount = 0;

        int fallbackBackoffLevel = 0;
        int fallbackBackoffWaitSlotsRemaining = 0;
        int fallbackBackoffConsecutiveFailures = 0;
        int maxFallbackBackoffLevelReached = 0;

}; // class Ter_Dlk_KiWan

} // namespace mac

#endif
