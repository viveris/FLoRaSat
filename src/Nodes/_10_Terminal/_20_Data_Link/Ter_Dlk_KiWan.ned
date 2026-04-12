package Nodes._10_Terminal._20_Data_Link;

import inet.linklayer.base.MacProtocolBase;
import inet.linklayer.contract.IMacProtocol;
import inet.queueing.contract.IPacketQueue;

module Ter_Dlk_KiWan extends MacProtocolBase like IMacProtocol
{
    parameters:
        @class(mac::Ter_Dlk_KiWan);

        // Radio configuration
        string radioModule = default("^.^.phy.radio");  // Path to radio module
        string address @mutable = default("auto");      // MAC address, 'auto' for auto-assigned
        int mtu = default(1500);                        // Maximum Transmission Unit

        // Mac parameters
        double ttwDuration @unit(s);                    // Total window duration per packet (e.g. 5400s = 1.5h)
        int Ntx = default(10);                          // Number of repetition slots per packet
        int numConcurrentTx;                            // Number of concurrent "servers" (interleaved packets)
        double ttxStart_min @unit(s);                   // Minimum random delay before tx in a slot
        double ttxStart_max @unit(s);                   // Maximum random delay before tx in a slot
        double ttxIdle_min @unit(s);                    // Minimum idle between tx within a slot (burst mode)
        double ttxIdle_max @unit(s);                    // Maximum idle between tx within a slot (burst mode)

        // Satellite detection parameters
        bool enableSatDetect = default(false);          // Enable satellite detection mechanism
        double tsdStart_min @unit(s) = default(0s);      // Minimum time before first detection period
        double tsdStart_max @unit(s) = default(0s);     // Maximum time before first detection period
        int Ndetect = default(1);                                    // Number of detection batches
        int NsdSync = default(1);                                    // Number of detection periods per batch
        double tsyncIdle @unit(s) = default(0s);         // Idle time between detection periods in a batch
        double tsdIdle @unit(s) = default(0s);           // Idle time between detection batches
        double satelliteDetectionProbability = default(0.9);           // Probability of detecting satellite when in view
        double minimumElevation = default(5);                        // Minimum elevation angle (degrees) for satellite detection

        // Satellite detection listen timings
        double detectInitialListen @unit(s) = default(0s);            // Initial listen duration
        double detectSuccessExtraMin @unit(s) = default(0s);          // Min extra listen when detected
        double detectSuccessExtraMax @unit(s) = default(0s);          // Max extra listen when detected
        double detectMissExtra @unit(s) = default(0s);                // Extra listen when miss in view

        // Satellite detection transmission policy
        bool neededLocalisation = default(true);        // true: spread tx over successful windows, false: burst after first successful detection
        int satDetectMaxSuccessfulWindows = default(0);              // Max successful windows allowed to transmit for one message
        int satDetectTxPerSuccessfulWindow = default(0);             // Tx per successful window in localisation mode
        int satDetectBurstTxCount = default(1);                      // Tx count in burst mode (no localisation)
        double satDetectBurstTxIdleMin @unit(s) = default(0s);        // Min idle between burst tx
        double satDetectBurstTxIdleMax @unit(s) = default(0s);        // Max idle between burst tx
        bool satDetectCloseWindowAfterWindowTxDone = default(false);     // Close current window as soon as planned tx are done

        // Automatic fallback between sat-detect and blind mode
        bool enableSatDetectFallback = default(false);  // Enable fallback logic based on recent sat-detect performance
        int fallbackWindowSize = default(10);                         // Number of latest sat-detect attempts in the rolling window
        double fallbackTargetRatio = default(0.8);                     // Target sat-detect success ratio y in [0,1]
        double fallbackDisableMarginPercent = default(0.1);            // Disable sat-detect if ratio < y * (1 - x/100)
        double fallbackEnableMarginPercent = default(0.1);             // Re-enable sat-detect if ratio > y + z/100
        int fallbackBackoffMaxLevel = default(4);       // Maximum backoff level when repeated sat-detect failures happen
        int fallbackBackoffFailuresToIncrease = default(3); // Consecutive failures required to increase one backoff level
        int fallbackBackoffBaseWaitSlots = default(1);  // Base slot wait; effective wait is base * (2^level - 1)

    submodules:
        queue: <default("DropTailQueue")> like IPacketQueue {
            parameters:
                packetCapacity = default(-1);
                @display("p=100,100;q=l2queue");
        }
}
