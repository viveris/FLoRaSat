//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public License
// along with this program.  If not, see http://www.gnu.org/licenses/.
//

#include "CustomReceiver.h"
#include "inet/common/INETMath.h"
#include "inet/physicallayer/wireless/common/analogmodel/packetlevel/ScalarNoise.h"
#include "inet/physicallayer/wireless/common/contract/packetlevel/SignalTag_m.h"
#include "inet/linklayer/common/MacAddressTag_m.h"

#include "Global/Messages/_30_Network/Net_CstRoutingTag_m.h"
#include "Nodes/_10_Terminal/_40_Application/Ter_App.h"
#include "Nodes/_10_Terminal/_60_Mobility/Ter_Mob.h"
#include "Nodes/_20_Satellite/_60_Mobility/Sat_Mob_SatelliteMobility.h"
#include "Global/Utilities/libnorad/cEcef.h"


#include <random>
#include <cmath>

using namespace mac;
using namespace channel;
using namespace routing;

namespace transceiver {

Define_Module(CustomReceiver);

CustomReceiver::CustomReceiver() :
    satIndex(-1),
    minCollisionOverlap(SIMTIME_ZERO),
    numCollisions(0),
    numCN0Failures(0),
    numPURejections(0),
    numCN0Rejections(0)
{
}

void CustomReceiver::initialize(int stage)
{    
    if (stage == INITSTAGE_LOCAL)
    {
        // Initialize center frequency and bandwidth from parameters
        centerFrequency = Hz(par("centerFrequency"));
        bandwidth = Hz(par("bandwidth"));
        // Expand bandwidth by 10kHz on each side to account for doppler
        bandwidth = Hz(bandwidth.get() + 20000);  // +20kHz total (±10kHz)
        
        // Check if this receiver is in a gateway (satellite) or terminal
        const char* parentClassName = getParentModule()->getClassName();
        if(strcmp(parentClassName, "radio::Sat_Dsl_Phy_CustomRadio") == 0) 
            iAmGateway = true;
        else 
            iAmGateway = false;
        

        // Load relative interference map file if specified
        relativeMapFile = par("relativeInterferenceMapFile").stdstringValue();
        if (!relativeMapFile.empty()) {
            try {
                relativeMapI0 = CSVReader::loadRelativeMap(relativeMapFile);
                EV_INFO << "Loaded relative interference map from: " << relativeMapFile << endl;
            } catch (const std::exception& e) {
                throw cRuntimeError("Failed to load relative interference map: %s", e.what());
            }
        } else {
            EV_INFO << "No relative interference map file specified, using default behavior" << endl;
        }
        
        // Load C/N0 reception map file if specified
        cn0MapFile = par("cn0MapFile").stdstringValue();
        if (!cn0MapFile.empty()) {
            try {
                cn0ReceptionMap = CSVReader::loadCN0ReceptionMap(cn0MapFile);
                EV_INFO << "Loaded C/N0 reception map from: " << cn0MapFile << endl;
            } catch (const std::exception& e) {
                throw cRuntimeError("Failed to load C/N0 map: %s", e.what());
            }
        } else {
            EV_INFO << "No C/N0 map file specified, using default behavior" << endl;
        }
        
        receptionCollisionSignal = registerSignal("receptionCollision");

        enableDoppler                   = par("enableDoppler").boolValue();
        useInterferenceMap              = par("useInterferenceMap").boolValue();

        // Logic to enable/disable different collision handling 
        enableCollisions                = par("enableCollisions").boolValue();
        enableCollisionOverlap          = par("enableCollisionOverlap").boolValue();
        minCollisionOverlap             = par("minCollisionOverlap").doubleValue();

        // normalizedLoad() parameters
        normalizedLoad_txBwHz           = par("normalizedLoad_txBwHz").doubleValue();
        normalizedLoad_maxDoppShiftHz   = par("normalizedLoad_maxDoppShiftHz").doubleValue();
        normalizedLoad_k                = par("normalizedLoad_k").doubleValue();
        normalizedLoad_n                = par("normalizedLoad_n").doubleValue();
        normalizedLoad_symb             = par("normalizedLoad_symb").doubleValue();

        // PerFromNormalizedLoad() parameters
        perFromLoad_a = par("perFromLoad_a").doubleValue();
        perFromLoad_b = par("perFromLoad_b").doubleValue();
        perFromLoad_c = par("perFromLoad_c").doubleValue();
        useLoadCn0PerCsv = par("useLoadCn0PerCsv").boolValue();

        loadCn0PerMapFile = par("loadCn0PerMapFile").stdstringValue();
        if (useLoadCn0PerCsv) {
            if (loadCn0PerMapFile.empty()) {
                throw cRuntimeError("useLoadCn0PerCsv is true but loadCn0PerMapFile is empty");
            }
            try {
                loadCn0PerMap = CSVReader::loadLoadCn0PerMap(loadCn0PerMapFile);
                EV_INFO << "Loaded load/CN0 PER map from: " << loadCn0PerMapFile << endl;
            }
            catch (const std::exception& e) {
                throw cRuntimeError("Failed to load load/CN0 PER map: %s", e.what());
            }
        }

        // PU (Treatment Unit) parameters
        maxPUs              = par("maxPUs").intValue();
        cn0ThresholdForPU   = par("cn0ThresholdForPU").doubleValue();

        // Initialize vector recorder for received power
        activePUsVector                             = new cOutVector("Active PUs");
        receivedPowerVector                         = new cOutVector("Received Power (dBm)");
        receivedCN0Vector                           = new cOutVector("Received C/N0 (dB-Hz)");
        expectedCN0Vector                           = new cOutVector("Expected C/N0 (dB-Hz)");
        relativeInterferenceVector                  = new cOutVector("Relative Interference Level (dB)");
        positionWhenInterferenceIsComputedVector    = new cOutVector("Satellite Position when Interference Computed");
        collisionEventVector                        = new cOutVector("Collision Event (1=collision, 0=no collision)");
        receptionStartTimeVector                    = new cOutVector("Reception Start Time (s)");
        normalizedLoadVector                        = new cOutVector("Normalized Load");
        perFromLoadVector                           = new cOutVector("PER From Load");
        dopplerRateVector                           = new cOutVector("Doppler Rate (Hz/s)");
        endDopplerVector                            = new cOutVector("Doppler at End of Reception (Hz)");
    }
    
    if (stage == INITSTAGE_LAST && iAmGateway)
        satIndex = getParentModule()->par("satIndex");
}



void CustomReceiver::finish()
{
    recordScalar("numCollisions", numCollisions);
    recordScalar("numCN0Failures", numCN0Failures);
    recordScalar("numPURejections", numPURejections);
    recordScalar("numCN0Rejections", numCN0Rejections);
}


bool CustomReceiver::computeIsReceptionPossible(const IListening *listening, const ITransmission *transmission) const
{
    // Gateway can receive any transmission
    // Terminal must match frequency parameters
    const CustomTransmission *customTransmission = check_and_cast<const CustomTransmission *>(transmission);
    
    if (iAmGateway) {
        return true;
    } else {
        // For terminals, check frequency compatibility
        return (customTransmission->getCenterFrequency() == centerFrequency);
    }
}

bool CustomReceiver::computeIsReceptionPossible(const IListening *listening, const IReception *reception, IRadioSignal::SignalPart part) const
{
    const CustomBandListening *customListening = check_and_cast<const CustomBandListening *>(listening);
    const CustomReception *customReception = check_and_cast<const CustomReception *>(reception);
    
    // Check frequency compatibility (for non-gateway)
    EV_INFO << "CustomReceiver::computeIsReceptionPossible - Frequency check: " << (customListening->getCenterFrequency() == customReception->getCenterFrequency() ? "match" : "mismatch") << endl;
    if (!iAmGateway && customListening->getCenterFrequency() != customReception->getCenterFrequency())
    {
        return false;
    }
    return true;
}


bool CustomReceiver::computeIsReceptionAttempted(const IListening *listening, const IReception *reception, IRadioSignal::SignalPart part, const IInterference *interference) const
{
    // PU logic is only applied at the gateway (satellite)
    if (!iAmGateway) {
        EV_INFO << "CustomReceiver::computeIsReceptionAttempted - Terminal, no PU limit." << endl;
        return true;
    }

    const CustomReception *customReception = check_and_cast<const CustomReception *>(reception);
    auto *mutableThis = const_cast<CustomReceiver *>(this);

    simtime_t startTime = customReception->getStartTime();
    simtime_t endTime   = customReception->getEndTime();

    // --- C/N0 check ---
    double cn0_dB = computeCn0Value(listening, customReception);
    const_cast<CustomReception *>(customReception)->setCn0_dB(cn0_dB);
    
    EV_INFO << "CustomReceiver::computeIsReceptionAttempted - C/N0 = " << cn0_dB
            << " dB-Hz, threshold = " << cn0ThresholdForPU << " dB-Hz" << endl;

    if (cn0_dB < cn0ThresholdForPU) {
        EV_INFO << "C/N0 below threshold, packet rejected (no PU allocated)." << endl;
        mutableThis->numCN0Rejections++;
        return false;
    }

    // --- PU availability check ---
    // Remove allocations that ended at or before the start of this reception,
    // so they do not count as concurrent.
    mutableThis->tuAllocations.erase(
        std::remove_if(mutableThis->tuAllocations.begin(), mutableThis->tuAllocations.end(),
            [startTime](const std::pair<simtime_t, simtime_t> &p) {
                return p.second <= startTime;
            }),
        mutableThis->tuAllocations.end()
    );

    // Count TUs concurrently occupied at startTime
    int activeTUs = 0;
    for (const auto &alloc : tuAllocations) {
        if (alloc.first <= startTime && alloc.second > startTime)
            activeTUs++;
    }

    EV_INFO << "Active PUs at t=" << startTime << ": " << activeTUs << " / " << maxPUs << endl;

    if (activeTUs >= maxPUs) {
        EV_INFO << "All " << maxPUs << " TUs busy, packet rejected." << endl;
        mutableThis->numPURejections++;
        return false;
    }

    // Allocate a PU for this reception interval [startTime, endTime]
    mutableThis->tuAllocations.push_back({startTime, endTime});
    EV_INFO << "PU allocated for [" << startTime << ", " << endTime
            << "], now using " << (activeTUs + 1) << " / " << maxPUs << " TUs." << endl;
    activePUsVector->record(activeTUs + 1);
    
    return true;
}


bool CustomReceiver::decideCN0Reception(double cn0_dB) const
{
    if (cn0ReceptionMap.entries.empty()) {
        // No C/N0 map loaded, always succeed
        std::cout << "No C/N0 map loaded, reception always succeeds." << std::endl;
        return true;
    }
    
    // Get failure rate from C/N0 map
    double failureRate = cn0ReceptionMap.getFailureRate(cn0_dB);
    
    // Stochastic decision
    double randomValue = uniform(0.0, 1.0);
    bool success = (randomValue > failureRate);
    
    EV_INFO << "C/N0 = " << cn0_dB << " dB, failure_rate = " << failureRate 
       << ", random = " << randomValue << " -> " << (success ? "SUCCESS" : "FAILURE") << endl;
    
    if (!success) {
        const_cast<CustomReceiver* >(this)->numCN0Failures++;
    }
    else {
        EV_INFO << "Reception succeeded based on C/N0 decision." << endl;
        receivedCN0Vector->record(cn0_dB);
    }
    
    return success;
}


const IReceptionDecision *CustomReceiver::computeReceptionDecision(const IListening *listening, const IReception *reception, IRadioSignal::SignalPart part, const IInterference *interference, const ISnir *snir) const
{
    // EV_INFO << "CustomReceiver::computeReceptionDecision" << endl;
    // auto isReceptionPossible = computeIsReceptionPossible(listening, reception, part);
    // EV_INFO << "Computing whether reception is possible: " << (isReceptionPossible ? "possible" : "impossible") << endl;

    // auto isReceptionAttempted = isReceptionPossible && computeIsReceptionAttempted(listening, reception, part, interference);
    // EV_INFO << "Computing whether reception is attempted: " << (isReceptionAttempted ? "attempted" : "not attempted") << endl;

    // auto isReceptionSuccessful = isReceptionAttempted && computeIsReceptionSuccessful(listening, reception, part, interference, snir);
    // EV_INFO << "Computing whether reception is successful: " << (isReceptionSuccessful ? "successful" : "failed") << endl;
    
    // return new ReceptionDecision(reception, part, isReceptionPossible, isReceptionAttempted, isReceptionSuccessful);
    

    // We do not use the isReceptionPossible and isReceptionAttempted logic in CustomRadio, 
    // as the reception is already filtered at the startReception and continueReception stages.  
    // This is because we want to apply the PU and C/N0 checks at the start of reception, 
    // and if they fail, we don't have to recompute the entire reception process at the continue and end stages.   

    return new ReceptionDecision(reception, part, true, true, true); 
}


Packet *CustomReceiver::computeReceivedPacket(const ISnir *snir, bool isReceptionSuccessful) const
{
    auto transmittedPacket = snir->getReception()->getTransmission()->getPacket();
    auto receivedPacket = transmittedPacket->dup();
    
    if (receivedPacket->findTag<CstRoutingTag>()) {
        // receivedPacket->removeTagIfPresent<inet::PacketProtocolTag>();
        receivedPacket->removeTagIfPresent<inet::MacAddressInd>();
        receivedPacket->removeTagIfPresent<inet::SignalPowerReq>();
        receivedPacket->removeTagIfPresent<inet::SnirInd>();
        receivedPacket->removeTagIfPresent<inet::SignalTimeInd>();
        receivedPacket->removeTagIfPresent<inet::ErrorRateInd>();
        receivedPacket->removeTagIfPresent<inet::MacAddressReq>();
    } else {
        receivedPacket->clearTags();
    }
    
    if (!isReceptionSuccessful)
        receivedPacket->setBitError(true);
    
    return receivedPacket;
}


const IReceptionResult *CustomReceiver::computeReceptionResult(const IListening *listening, const IReception *reception, const IInterference *interference, const ISnir *snir, const std::vector<const IReceptionDecision *> *decisions) const
{
    bool isReceptionSuccessful = true;
    for (auto decision : *decisions)
        isReceptionSuccessful &= decision->isReceptionSuccessful();
    
    auto packet = computeReceivedPacket(snir, isReceptionSuccessful);
    
    auto signalPowerInd = packet->addTagIfAbsent<SignalPowerInd>();
    const CustomReception *customReception = check_and_cast<const CustomReception *>(reception);
    W signalPower = customReception->getPower();
    signalPowerInd->setPower(signalPower);
    
    auto snirInd = packet->addTagIfAbsent<SnirInd>();
    snirInd->setMinimumSnir(snir->getMin());
    snirInd->setMaximumSnir(snir->getMax());
    
    auto signalTimeInd = packet->addTagIfAbsent<SignalTimeInd>();
    signalTimeInd->setStartTime(reception->getStartTime());
    signalTimeInd->setEndTime(reception->getEndTime());
    
    auto errorRateInd = packet->addTagIfAbsent<ErrorRateInd>();
    errorRateInd->setPacketErrorRate(errorModel ? errorModel->computePacketErrorRate(snir, IRadioSignal::SIGNAL_PART_WHOLE) : 0.0);
    errorRateInd->setBitErrorRate(errorModel ? errorModel->computeBitErrorRate(snir, IRadioSignal::SIGNAL_PART_WHOLE) : 0.0);
    errorRateInd->setSymbolErrorRate(errorModel ? errorModel->computeSymbolErrorRate(snir, IRadioSignal::SIGNAL_PART_WHOLE) : 0.0);
    
    return new ReceptionResult(reception, decisions, packet);
}


bool CustomReceiver::computeIsReceptionSuccessful(const IListening *listening, const IReception *reception, IRadioSignal::SignalPart part, const IInterference *interference, const ISnir *snir) const
{
    const CustomReception *customReception = check_and_cast<const CustomReception *>(reception);
    auto interferingReceptions = interference->getInterferingReceptions();

        EV_INFO << "CustomReceiver::computeIsReceptionSuccessful - Checking for collisions with " << interferingReceptions->size() << " interfering receptions" << endl;
        EV_INFO << "Enable collisions: " << (enableCollisions ? "YES" : "NO")
            << ", Enable collision overlap: " << (enableCollisionOverlap ? "YES" : "NO") << endl;

    // Record start time of reception for validation
    receptionStartTimeVector->record(customReception->getStartTime().dbl());

    if (enableDoppler) {
        // ---- Doppler rate computation ----
        // 1) Doppler shift at the START of reception (already stored in the reception object)
        const CustomTransmission *customTransmission = check_and_cast<const CustomTransmission *>(customReception->getTransmission());
        Hz originalFreq       = customTransmission->getActualTransmissionFrequency();
        Hz dopplerFreqAtStart = customReception->getDopplerShiftedFrequency();
        double dopplerShift_start = dopplerFreqAtStart.get() - originalFreq.get(); // Hz

        // 2) Doppler shift at the END of reception: call the analog model again (satellite has moved)
        const IRadio         *receiverRadio  = listening->getReceiver();
        const IRadioMedium   *radioMedium    = receiverRadio->getMedium();
        const channel::CustomPHYAnalogModel *analogModel =
            check_and_cast<const channel::CustomPHYAnalogModel *>(radioMedium->getAnalogModel());
        Hz dopplerFreqAtEnd   = analogModel->computeDopplerFrequency(receiverRadio, customTransmission);
        double dopplerShift_end = dopplerFreqAtEnd.get() - originalFreq.get(); // Hz
        endDopplerVector->record(dopplerFreqAtEnd.get());

        // 3) Doppler rate = Δ(Doppler shift) / packet duration  [Hz/s]
        double packetDuration = (customReception->getEndTime() - customReception->getStartTime()).dbl();
        double dopplerRate    = (packetDuration > 0.0) ? (dopplerShift_end - dopplerShift_start) / packetDuration : 0.0;

        EV_INFO << "Doppler shift at start: " << dopplerShift_start / 1e3 << " kHz"
                << ", at end: "  << dopplerShift_end   / 1e3 << " kHz"
                << ", packet duration: " << packetDuration << " s"
                << ", Doppler rate: " << dopplerRate << " Hz/s" << endl;
        dopplerRateVector->record(dopplerRate);
        // ---- End Doppler rate computation ----
    }

    // Take the C/N0 value computed at the start of reception (stored in the reception object)
    double cn0_dB = customReception->getCn0_dB();
    EV_INFO << "Reception C/N0: " << cn0_dB << " dB-HZ" << endl;

    int overlappingInterferers = countOverlappingInterferers(customReception, interference);
    int concurrentTransmissions = overlappingInterferers + 1; // include the current packet
    double normalizedLoad = concurrentTransmissionsToNormalizedLoad(concurrentTransmissions);

    double perFromLoad = 0.0;
    if (useLoadCn0PerCsv && !loadCn0PerMap.perGrid.empty()) {
        perFromLoad = computePerFromLoadAndCn0(normalizedLoad, cn0_dB);
    } else {
        perFromLoad = computePerFromLoad(normalizedLoad);
    }

    auto *mutableReception = const_cast<CustomReception *>(customReception);
    mutableReception->setInterferingPacketCount(overlappingInterferers);
    mutableReception->setNormalizedLoad(normalizedLoad);
    mutableReception->setPerFromLoad(perFromLoad);
    normalizedLoadVector->record(normalizedLoad);
    perFromLoadVector->record(perFromLoad);

    EV_INFO << "Interfering packets during reception: " << overlappingInterferers
            << ", concurrent transmissions: " << concurrentTransmissions
            << ", normalized load: " << normalizedLoad
            << "," << (useLoadCn0PerCsv ? " PER(load,C/N0): " : " PER(load): ") << perFromLoad
            << " (mode=" << (useLoadCn0PerCsv ? "csv" : "average") << ")" << endl;
    
    // If collision handling is disabled, keep C/N0-only behavior.
    if (!enableCollisions) {
        expectedCN0Vector->record(cn0_dB);
        if (decideCN0Reception(cn0_dB)) {
            return true;
        }
        return false;
    }        
    
    // If collision overlap detection is enabled, check for temporal overlap with interferers        
    if (enableCollisionOverlap && detectCollisionOverlap(customReception, interference)) {
        const_cast<CustomReceiver *>(this)->emit(receptionCollisionSignal, true);
        const_cast<CustomReceiver *>(this)->numCollisions++;
        collisionEventVector->record(1);
        return false;   
    } 

    // Independent per-packet collision decision from PER(load,C/N0).
    // This does not propagate collision status to any concurrent packet.
    if (!ComputeSuccessUsingPerFromLoad(perFromLoad)) {
        const_cast<CustomReceiver *>(this)->emit(receptionCollisionSignal, true);
        const_cast<CustomReceiver *>(this)->numCollisions++;
        collisionEventVector->record(1);
        return false;
    }

    collisionEventVector->record(0);
    W receivedPower = customReception->getPower();
    double receivedPower_dBm = math::mW2dBmW(receivedPower.get() * 1000);
    receivedPowerVector->record(receivedPower_dBm);
    return true; // No collision detected, reception successful
}

int CustomReceiver::
countOverlappingInterferers(const CustomReception *customReception, const IInterference *interference) const
{
    auto interferingReceptions = interference->getInterferingReceptions();
    if (interferingReceptions->empty()) {
        return 0;
    }

    simtime_t start_x = customReception->getStartTime();
    simtime_t end_x = customReception->getEndTime();
    int count = 0;

    for (auto interferingReception : *interferingReceptions) {
        const CustomReception *customInterference = check_and_cast<const CustomReception *>(interferingReception);
        simtime_t start_y = customInterference->getStartTime();
        simtime_t end_y = customInterference->getEndTime();
        simtime_t overlapDuration = std::min(end_x, end_y) - std::max(start_x, start_y);
        if (overlapDuration > SIMTIME_ZERO) {
            count++;
        }
    }

    return count;
}

double CustomReceiver::concurrentTransmissionsToNormalizedLoad(int concurrentTransmissions) const
{
    // Simplification: 1 concurrent transmission == 1 msg/s.
    int msgPerSecond = std::max(0, concurrentTransmissions);
    return computeNormalizedLoad(msgPerSecond);
}

double CustomReceiver::computeNormalizedLoad(int msgPerSecond) const
{
    const double txBwHz = normalizedLoad_txBwHz;
    const double maxDoppShiftHz = normalizedLoad_maxDoppShiftHz;
    const double rxBwHz = txBwHz + 2.0 * maxDoppShiftHz;
    const double k = normalizedLoad_k;
    const double n = normalizedLoad_n;
    const double r = k / n;
    const double symbPerFrame = normalizedLoad_symb * n;
    const double infoBitPerFrame = symbPerFrame * r;

    return msgPerSecond * infoBitPerFrame / rxBwHz;
}

// If no load/CN0-to-PER map is provided, use a simple polynomial approximation to get PER from normalized load, independent of C/N0.
double CustomReceiver::computePerFromLoad(double normalizedLoad) const
{
    // Average PER(load) polynomial approximation (independent of C/N0).
    double x = normalizedLoad;
    double per = perFromLoad_a * x * x * x - perFromLoad_b * x * x + perFromLoad_c * x;
    if (per < 0.0) {
        per = 0.0;
    } else if (per > 1.0) {
        per = 1.0;
    }
    return per;
}

// If a load/CN0-to-PER map is provided, use it to get a more accurate PER value based on both load and C/N0.
double CustomReceiver::computePerFromLoadAndCn0(double normalizedLoad, double cn0_dB) const
{
    return loadCn0PerMap.getPer(normalizedLoad, cn0_dB);
}


bool CustomReceiver::ComputeSuccessUsingPerFromLoad(double perFromLoad) const
{
    if (perFromLoad <= 0.0) {
        EV_INFO << "PER(load) = " << perFromLoad << " <= 0, reception automatically successful." << endl;
        return true;
    }

    double randomValue = uniform(0.0, 1.0);
    bool success = (randomValue > perFromLoad);
    EV_INFO << "PER(load) = " << perFromLoad << ", random = " << randomValue
            << " -> " << (success ? "SUCCESS" : "FAILURE") << endl;
    return success;
}

double CustomReceiver::computeCn0Value(const IListening *listening, const CustomReception *customReception) const
{
    const auto *receiverRadio = listening->getReceiver();
    const auto *receiverMobility = receiverRadio->getAntenna()->getMobility();

    const auto *receiverSatMobility = receiverMobility ? dynamic_cast<const mobility::Sat_Mob_SatelliteMobility *>(receiverMobility) : nullptr;

    double satelliteLatDeg = receiverSatMobility->getLatitude();
    double satelliteLonDeg = receiverSatMobility->getLongitude();

    EV_INFO << "CustomReceiver::computeCn0Value - Satellite position (lat, lon): (" << satelliteLatDeg << ", " << satelliteLonDeg << ")" << endl;
    
    // Retrive the received power
    W receivedPower = customReception->getPower();
    double receivedPower_dBm = math::mW2dBmW(receivedPower.get() * 1000);
    EV_INFO << "Reception Power: " << receivedPower << " (" << receivedPower_dBm << " dBm)" << endl;

    // Compute system noise power spectral density N0 = k*T_sys
    double k = 1.38064852e-23;  // Boltzmann constant
    double T_sys = 578.6;       // System temperature in Kelvin
    double noise = k * T_sys;

    double noiseAdjustment = 0; // Adjustment factor to match expected noise floor

    double relativeInterference_dB = 0.0;
    if (useInterferenceMap) {
        double relativeInterference_dB = relativeMapI0.getValue(satelliteLonDeg, satelliteLatDeg);
    }
    else {
        relativeInterference_dB = 0.0; // No interference map, so no adjustment
    }

    EV_INFO << "Base Noise Power Spectral Density N0: " << math::fraction2dB(noise) << " dBW/Hz" << endl;

    double noise_dBm = math::fraction2dB(noise) + 30 + relativeInterference_dB + noiseAdjustment; // Convert to dBm

    // Record the relative interference level
    relativeInterferenceVector->record(relativeInterference_dB);

    // Encode the lat, lon when interference map is used
    int roundedLatitude = (int)round(satelliteLatDeg);
    int roundedLongitude = (int)round(satelliteLonDeg);
    double positionEncoded = roundedLatitude * 1000.0 + (roundedLongitude + 180.0);
    positionWhenInterferenceIsComputedVector->record(positionEncoded);

    EV_INFO << "Relative Interference Level: " << relativeInterference_dB << " dB" << endl;
    EV_INFO << "System Noise and interferences Power: " << noise << " W (" << noise_dBm << " dBm)" << endl;

    // Compute C/N0
    return receivedPower_dBm - noise_dBm;
}


bool CustomReceiver::detectCollisionOverlap(const CustomReception *customReception, const IInterference *interference) const
{
    auto interferingReceptions = interference->getInterferingReceptions();
    if (interferingReceptions->empty()) {
        return false;
    }

    simtime_t start_x = customReception->getStartTime();
    simtime_t end_x = customReception->getEndTime();
    Hz freq_x = customReception->getDopplerShiftedFrequency();

    // Check for temporal OR frequency overlap
    for (auto interferingReception : *interferingReceptions) {
        const CustomReception *customInterference = check_and_cast<const CustomReception *>(interferingReception);

        simtime_t start_y = customInterference->getStartTime();
        simtime_t end_y = customInterference->getEndTime();
        Hz freq_y = customInterference->getDopplerShiftedFrequency();

        // Temporal overlap check
        simtime_t overlapDuration = std::min(end_x, end_y) - std::max(start_x, start_y);
        bool temporalOverlap = overlapDuration > SIMTIME_ZERO;
        bool overlapExceedsThreshold = overlapDuration >= minCollisionOverlap;

        // Frequency overlap check: separated by less than 1200 Hz
        double freqSeparation = std::abs(freq_x.get() - freq_y.get());
        bool frequencyOverlap = freqSeparation < 1200.0;

        EV_INFO << "Temporal overlap: " << (temporalOverlap ? "YES" : "NO") << ", overlap duration: " << overlapDuration << endl;
        EV_INFO << "Overlap duration exceeds threshold: " << (overlapExceedsThreshold ? "YES" : "NO") << ", threshold: " << minCollisionOverlap << endl;
        EV_INFO << "Frequency overlap: " << (frequencyOverlap ? "YES" : "NO") << ", frequency separation: " << freqSeparation << " Hz" << endl;
        EV_INFO << "Collision condition met: " << (temporalOverlap && overlapExceedsThreshold && frequencyOverlap ? "YES" : "NO") << endl;

        // Collision detected due to temporal or frequency overlap
        if (temporalOverlap && overlapExceedsThreshold && frequencyOverlap) {
            EV_INFO << "Collision detected: temporal overlap AND frequency overlap" << endl;
            return true;
        }
    }
    EV_INFO << "No collision detected based on temporal and frequency overlap checks." << endl;
    return false;
}


const IListening *CustomReceiver::createListening(const IRadio *radio, const simtime_t startTime, const simtime_t endTime, const Coord &startPosition, const Coord &endPosition) const
{
    // Use configured center frequency and bandwidth
    return new CustomBandListening(radio, startTime, endTime, startPosition, endPosition, centerFrequency, bandwidth);
}


const IListeningDecision *CustomReceiver::computeListeningDecision(const IListening *listening, const IInterference *interference) const
{
    const IRadio *receiver = listening->getReceiver();
    const IRadioMedium *radioMedium = receiver->getMedium();
    const IAnalogModel *analogModel = radioMedium->getAnalogModel();
    const INoise *noise = analogModel->computeNoise(listening, interference);
    const ScalarNoise *customNoise = check_and_cast<const ScalarNoise *>(noise);
    W maxPower = customNoise->computeMaxPower(listening->getStartTime(), listening->getEndTime());
    bool isListeningPossible = maxPower >= energyDetection;
    delete noise;
    
    EV_DEBUG << "Computing whether listening is possible: maximum power = " << maxPower 
             << ", energy detection = " << energyDetection 
             << " -> listening is " << (isListeningPossible ? "possible" : "impossible") << endl;
    
    return new ListeningDecision(listening, isListeningPossible);
}
} // namespace transceiver
