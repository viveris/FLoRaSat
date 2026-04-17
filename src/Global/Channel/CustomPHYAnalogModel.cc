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

#include "CustomPHYAnalogModel.h"
#include "Global/Antenna/CustomAntenna.h"
#include "inet/physicallayer/wireless/common/contract/packetlevel/IRadioMedium.h"
#include "inet/physicallayer/wireless/common/analogmodel/packetlevel/ScalarAnalogModel.h"
#include "inet/physicallayer/wireless/common/analogmodel/packetlevel/ScalarReception.h"
#include "Global/Transceiver/CustomReception.h"
#include "Global/Transceiver/CustomTransmission.h"
#include "Global/Transceiver/CustomReceiver.h"
#include "Nodes/_20_Satellite/_60_Mobility/Sat_Mob_SatelliteMobility.h"
#include "Nodes/_10_Terminal/_60_Mobility/Ter_Mob.h"
#include "Global/Antenna/Mobility/TerminalSatelliteGeometry.h"
#include "Global/Utilities/libnorad/cEcef.h"
#include "inet/common/INETMath.h"



using namespace mobility;
using namespace transceiver;

namespace channel {

Define_Module(CustomPHYAnalogModel);

void CustomPHYAnalogModel::initialize(int stage)
{
    ScalarAnalogModelBase::initialize(stage);
    
    if (stage == INITSTAGE_LOCAL) {
        rxAntennaGain_a = par("rxAntennaGain_a").doubleValue();
        rxAntennaGain_b = par("rxAntennaGain_b").doubleValue();
        rxAntennaGain_c = par("rxAntennaGain_c").doubleValue();
        adjustment_dB = par("adjustment_dB").doubleValue();
        txAntennaPatternAdjustement_dB = par("txAntennaPatternAdjustement_dB").doubleValue();

        enableDoppler   = par("enableDoppler").boolValue();

        
        // Initialize vector recorder for received power
        expectedReceivedPowerVector = new cOutVector("Expected Received Power (dBm)");
        txAntennaGainVector         = new cOutVector("Transmitter Antenna Gain (dB)");
        rxAntennaGainVector         = new cOutVector("Receiver Antenna Gain (dB)");
        startDopplerVector          = new cOutVector("Reception Doppler (Hz)");
    }
}

std::ostream& CustomPHYAnalogModel::printToStream(std::ostream& stream, int level, int evFlags) const
{
    return stream << "CustomPHYAnalogModel";
}

W CustomPHYAnalogModel::computeReceptionPower(const IRadio *receiverRadio, const ITransmission *transmission, const IArrival *arrival) const
{
    const IRadioMedium *radioMedium = receiverRadio->getMedium();
    const IRadio *transmitterRadio = transmission->getTransmitter();

    const IAntenna *receiverAntenna = receiverRadio->getAntenna();
    const IAntenna *transmitterAntenna = transmitterRadio->getAntenna();

    IMobility *receiverMobility = receiverAntenna->getMobility();
    IMobility *transmitterMobility = transmitterAntenna->getMobility();

    double distance = 0; // meters

    // Compute distance between transmitter and receiver based on mobility types
    if (const Ter_Mob *receiverGroundMobility = dynamic_cast<const Ter_Mob*>(receiverMobility))
    {
        if (const Sat_Mob_SatelliteMobility *transmitterSatMobility = dynamic_cast<const Sat_Mob_SatelliteMobility*>(transmitterMobility))
            distance = receiverGroundMobility->getDistance(transmitterSatMobility->getLatitude(), transmitterSatMobility->getLongitude(), transmitterSatMobility->getAltitude());

        if (const Ter_Mob *transmitterGroundMobility = dynamic_cast<const Ter_Mob*>(transmitterMobility))
            distance = receiverGroundMobility->getDistance(transmitterGroundMobility->getLatitude(), transmitterGroundMobility->getLongitude(), 0);
    }

    if (const Sat_Mob_SatelliteMobility *receiverSatMobility = dynamic_cast<const Sat_Mob_SatelliteMobility*>(receiverMobility))
    {
        if (const Sat_Mob_SatelliteMobility *transmitterSatMobility = dynamic_cast<const Sat_Mob_SatelliteMobility*>(transmitterMobility))
            distance = receiverSatMobility->getDistance(transmitterSatMobility->getLatitude(), transmitterSatMobility->getLongitude(), transmitterSatMobility->getAltitude());

        if (const Ter_Mob *transmitterGroundMobility = dynamic_cast<const Ter_Mob*>(transmitterMobility))
            distance = receiverSatMobility->getDistance(transmitterGroundMobility->getLatitude(), transmitterGroundMobility->getLongitude(), 0);

        distance = distance * 1000; // SatelliteMobility->getDistance() returns km
    }

    const INarrowbandSignal *narrowbandSignalAnalogModel = check_and_cast<const INarrowbandSignal *>(transmission->getAnalogModel());
    const IScalarSignal *scalarSignalAnalogModel = check_and_cast<const IScalarSignal *>(transmission->getAnalogModel());
    const Coord receptionStartPosition = arrival->getStartPosition();
    const Coord receptionEndPosition = arrival->getEndPosition();

    mps propagationSpeed = radioMedium->getPropagation()->getPropagationSpeed();
    Hz centerFrequency = Hz(narrowbandSignalAnalogModel->getCenterFrequency());

    // Compute antenna gains
    // EV << "CustomPHYAnalogModel::computeReceptionPower antenna" << transmission->getTransmitterAntennaGain() << endl;
    // double txAntennaGain = computeAntennaGain(transmission->getTransmitterAntennaGain(), transmission->getStartPosition(), arrival->getStartPosition(), transmission->getStartOrientation());
    
    // For satellite receivers, use omnidirectional azimuth model with elevation-dependent gain
    double rxAntennaGain_dB = 0.0;

    // Compute elevation angle
    const auto *transmitterSatMobility = dynamic_cast<const Sat_Mob_SatelliteMobility *>(transmitterMobility);
    const auto *receiverSatMobility = receiverMobility ? dynamic_cast<const Sat_Mob_SatelliteMobility *>(receiverMobility) : nullptr;
    const auto *transmitterTerMobility = dynamic_cast<const Ter_Mob *>(transmitterMobility);

    double terminalLatDeg = 0.0;
    double terminalLonDeg = 0.0;
    double terminalAltKm = 0.0;
    double satelliteLatDeg = 0.0;
    double satelliteLonDeg = 0.0;
    double satelliteAltKm = 0.0;

    terminalLatDeg = transmitterTerMobility->getLatitude();
    terminalLonDeg = transmitterTerMobility->getLongitude();
    terminalAltKm = transmission->getStartPosition().z;
    satelliteLatDeg = receiverSatMobility->getLatitude();
    satelliteLonDeg = receiverSatMobility->getLongitude();
    satelliteAltKm = receiverSatMobility->getAltitude();

    EV_DETAIL << "CustomPHYAnalogModel::computeReceptionPower - Terminal (lat, lon, alt): (" << terminalLatDeg << ", " << terminalLonDeg << ", " << terminalAltKm << " km)" << endl;
    EV_DETAIL << "CustomPHYAnalogModel::computeReceptionPower - Satellite (lat, lon, alt): (" << satelliteLatDeg << ", " << satelliteLonDeg << ", " << satelliteAltKm << " km)" << endl;

    auto angles = antenna::mobility::computeTerminalSatelliteElevationAzimuth(terminalLatDeg, terminalLonDeg, terminalAltKm,
                                                                              satelliteLatDeg, satelliteLonDeg, satelliteAltKm);
    double theta_rad = angles.elevationRad;
    double theta_deg = angles.elevationDeg;
    double phi_rad = angles.azimuthRad;
    double phi_deg = angles.azimuthDeg;

    EV_DETAIL << "CustomPHYAnalogModel::computeReceptionPower - theta_rad: " << theta_rad << " - theta_deg: " << theta_deg << endl;
    EV_DETAIL << "CustomPHYAnalogModel::computeReceptionPower - phi_rad: " << phi_rad << " - phi_deg: " << phi_deg << endl;

    double r_E = 6371.0; // Earth's radius in km
    double r_S = receiverSatMobility->getAltitude() + r_E; // Satellite distance from Earth's center in km
    double psi_rad = asin(r_E/r_S * cos(theta_rad)); // Nadir angle in radians
    double psi_zero_rad = asin(r_E/r_S); // Nadir angle at horizon in radians



    // Perfect function for the antenna reception
    rxAntennaGain_dB = rxAntennaGain_a*cos(rxAntennaGain_b*psi_rad/psi_zero_rad)-rxAntennaGain_c;

    EV_DETAIL << "Satellite Receiver - Off-nadir angle: " << rad2deg(psi_rad) << "° => Omnidirectional gain: " << rxAntennaGain_dB << " dB" << endl;

    const auto *customTransmitterAntenna = check_and_cast<const antenna::CustomAntenna *>(transmitterAntenna);
    double txAntennaGain = customTransmitterAntenna->computeGainFromAngles(theta_rad, phi_rad);

    // Compute path loss using medium's path loss model (includes FSPL + polarization + fading)
    double pathLoss = radioMedium->getPathLoss()->computePathLoss(propagationSpeed, centerFrequency, m(distance));
    
    // Compute obstacle loss if available
    double obstacleLoss = radioMedium->getObstacleLoss() ? 
        radioMedium->getObstacleLoss()->computeObstacleLoss(narrowbandSignalAnalogModel->getCenterFrequency(), transmission->getStartPosition(), receptionStartPosition) : 1;
    
    W transmissionPower = scalarSignalAnalogModel->getPower();
    
    // Convert to dB for logging
    double txPowerW = transmissionPower.get();
    double txPower_dBm = math::mW2dBmW(txPowerW * 1000.0);
    double pathLoss_dB = (pathLoss > 0.0) ? math::fraction2dB(pathLoss) : -INFINITY;
    double txAntennaGain_dB = (txAntennaGain > 0.0) ? math::fraction2dB(txAntennaGain) : -INFINITY;

    // Remove the transmit power of the antenna pattern
    txAntennaGain_dB  -= txAntennaPatternAdjustement_dB;
    txAntennaGain = math::dB2fraction(txAntennaGain_dB);

    
    EV_INFO << "Link budget calculation:" << endl;
    EV_INFO << "  Transmission Power: " << transmissionPower << " (" << txPower_dBm << " dBm)" << endl;
    EV_INFO << "  Distance: " << distance << " m" << endl;
    EV_INFO << "  Path Loss (total): " << pathLoss << " (" << pathLoss_dB << " dB)" << endl;
    EV_INFO << "  Transmitter Antenna Gain: " << txAntennaGain << " (" << txAntennaGain_dB << " dB)" << endl;
    EV_INFO << "  Receiver Antenna Gain: " << rxAntennaGain_dB << " dB" << endl;

    // Convert receiver antenna gain from dB to linear
    double rxAntennaGain = math::dB2fraction(rxAntennaGain_dB);

    // Account for minor unmodeled effects
    double adjustment = math::dB2fraction(adjustment_dB);
    
    // Compute received power: Pr = Pt * Gtx * Grx * pathLoss * obstacleLoss * adjustment
    W receivedPower = transmissionPower * std::min(1.0, txAntennaGain * rxAntennaGain * pathLoss * obstacleLoss * adjustment);
    
    // Convert to dBm for logging and recording
    double receivedPower_dBm = math::mW2dBmW(receivedPower.get() * 1000.0);
    
    EV_INFO << "  Received Power: " << receivedPower << " (" << receivedPower_dBm << " dBm)" << endl;
    
    // Record received power in vector for post-processing
    expectedReceivedPowerVector->record(receivedPower_dBm);

    // Record components of the link budget for validation
    txAntennaGainVector->record(txAntennaGain_dB);
    rxAntennaGainVector->record(rxAntennaGain_dB);
    
    return receivedPower;
}

Hz CustomPHYAnalogModel::computeDopplerFrequency(const IRadio *receiverRadio, const ITransmission *transmission) const
{
    const CustomTransmission *customTransmission = check_and_cast<const CustomTransmission *>(transmission);
    Hz originalFreq = customTransmission->getActualTransmissionFrequency();

    const IRadio *transmitterRadio = transmission->getTransmitter();
    IMobility *receiverMobility   = receiverRadio->getAntenna()->getMobility();
    IMobility *transmitterMobility = transmitterRadio->getAntenna()->getMobility();

    const auto *transmitterTerMobility = dynamic_cast<const mobility::Ter_Mob *>(transmitterMobility);
    const auto *receiverSatMobility    = receiverMobility ? dynamic_cast<const mobility::Sat_Mob_SatelliteMobility *>(receiverMobility) : nullptr;

    // Fallback: return original frequency if not the expected mobility types
    if (!transmitterTerMobility || !receiverSatMobility) {
        EV_WARN << "computeDopplerFrequency: unexpected mobility types, returning original frequency." << endl;
        return originalFreq;
    }

    double terminalLatDeg = transmitterTerMobility->getLatitude();
    double terminalLonDeg = transmitterTerMobility->getLongitude();
    double terminalAltKm  = transmitterMobility->getCurrentPosition().z / 1000.0; // m -> km
    double satelliteLatDeg = receiverSatMobility->getLatitude();
    double satelliteLonDeg = receiverSatMobility->getLongitude();
    double satelliteAltKm  = receiverSatMobility->getAltitude();

    cEcef terminalEcef(terminalLatDeg, terminalLonDeg, terminalAltKm);
    cEcef satelliteEcef(satelliteLatDeg, satelliteLonDeg, satelliteAltKm);

    // Use real ECEF velocity from satellite mobility (m/s)
    Coord rxVel;
    if (auto *satMobility = dynamic_cast<mobility::Sat_Mob_SatelliteMobility *>(receiverMobility)) {
        EV_DETAIL << "Satellite real velocity (m/s): " << satMobility->getRealVelocity() << endl;
        rxVel = satMobility->getRealVelocity();
    }

    // Relative position vector in ECEF (km)
    Coord relativePos(
        satelliteEcef.getX() - terminalEcef.getX(),
        satelliteEcef.getY() - terminalEcef.getY(),
        satelliteEcef.getZ() - terminalEcef.getZ()
    );
    double distance = relativePos.length();
    EV_DETAIL << "computeDopplerFrequency: relative position (km): " << relativePos << ", distance: " << distance << " km" << endl;

    // Convert rxVel from m/s to km/s for consistency with relativePos (km)
    Coord rxVelKmPerS = rxVel / 1000.0;

    double relativeVelAlongLOS = (relativePos.x * rxVelKmPerS.x +
                                  relativePos.y * rxVelKmPerS.y +
                                  relativePos.z * rxVelKmPerS.z) / distance;
    // Positive radial velocity => satellite is approaching terminal
    double radialVelocity = -relativeVelAlongLOS; // km/s

    // Doppler: f_rx = f_tx * (c + v_r) / c
    double c = 299792.458; // km/s
    double dopplerShiftedFreqValue = originalFreq.get() * (c + radialVelocity) / c;
    double dopplerShift = dopplerShiftedFreqValue - originalFreq.get();

    EV_INFO << "computeDopplerFrequency: original=" << originalFreq
            << ", radial_vel=" << radialVelocity
            << " km/s, shifted=" << dopplerShiftedFreqValue / 1e6
            << " MHz (shift=" << dopplerShift / 1e6 << " MHz)" << endl;

    return Hz(dopplerShiftedFreqValue);
}

const IReception *CustomPHYAnalogModel::computeReception(const IRadio *receiverRadio, const ITransmission *transmission, const IArrival *arrival) const
{
    const CustomTransmission *customTransmission = check_and_cast<const CustomTransmission *>(transmission);
    const simtime_t receptionStartTime = arrival->getStartTime();
    const simtime_t receptionEndTime = arrival->getEndTime();
    const Quaternion receptionStartOrientation = arrival->getStartOrientation();
    const Quaternion receptionEndOrientation = arrival->getEndOrientation();
    const Coord receptionStartPosition = arrival->getStartPosition();
    const Coord receptionEndPosition = arrival->getEndPosition();

    W receivedPower    = computeReceptionPower(receiverRadio, transmission, arrival);
    Hz centerFrequency = customTransmission->getCenterFrequency();
    Hz bandwidth       = customTransmission->getBandwidth();
    Hz originalFreq    = customTransmission->getActualTransmissionFrequency();

    // Compute or bypass Doppler shift
    Hz receptionFreq = enableDoppler ? computeDopplerFrequency(receiverRadio, transmission) : originalFreq;

    if (!enableDoppler) {
        EV_INFO << "computeReception: Doppler disabled, using original frequency " << originalFreq << endl;
    }

    CustomReception *reception = new CustomReception(
        receiverRadio,
        transmission,
        receptionStartTime,
        receptionEndTime,
        receptionStartPosition,
        receptionEndPosition,
        receptionStartOrientation,
        receptionEndOrientation,
        centerFrequency,
        bandwidth,
        receivedPower);

    reception->setDopplerShiftedFrequency(receptionFreq);
    startDopplerVector->record(receptionFreq.get() - originalFreq.get());
    return reception;
}

void CustomPHYAnalogModel::finish()
{
    // Clean up vector recorder
    delete expectedReceivedPowerVector;
    delete txAntennaGainVector;
    delete rxAntennaGainVector;
    delete startDopplerVector;  
}

} // namespace channel
