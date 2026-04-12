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

#ifndef CUSTOMPHYANALOGMODEL_H_
#define CUSTOMPHYANALOGMODEL_H_

#include "inet/physicallayer/wireless/common/base/packetlevel/ScalarAnalogModelBase.h"
#include "inet/physicallayer/wireless/common/radio/packetlevel/BandListening.h"
#include "inet/physicallayer/wireless/common/analogmodel/packetlevel/ScalarNoise.h"
#include "Global/Channel/CustomBandListening.h"
#include "Global/Utilities/CSVReader.h"
#include "../../Nodes/_10_Terminal/_60_Mobility/Ter_Mob.h"
#include "Nodes/_20_Satellite/_60_Mobility/Sat_Mob_SatelliteMobility.h"
#include "Nodes/_30_Station/_60_Mobility/Sta_Mob_StationMobility.h"

using namespace utilities;

namespace channel {

class CustomPHYAnalogModel : public ScalarAnalogModelBase
{
protected:
    
    // Statistics counters
    double totalReceivedPower_dBm;
    int packetReceivedCount;

    double rxAntennaGain_a;
    double rxAntennaGain_b;
    double rxAntennaGain_c;
    double adjustment_dB;
    double txAntennaPatternAdjustement_dB;

    bool enableDoppler;
    
    // Vector recorder for received power
    cOutVector *expectedReceivedPowerVector;
    cOutVector *pathLossVector;
    cOutVector *txAntennaGainVector;
    cOutVector *rxAntennaGainVector;
    cOutVector *startDopplerVector;

protected:
    virtual void initialize(int stage) override;
    virtual void finish() override;

public:
    /**
     * Compute the Doppler-shifted reception frequency.
     * Uses the satellite receiver velocity and the line-of-sight vector
     * relative to the ground terminal to derive the radial velocity.
     * Records radialVelocity, dopplerShift and receivedFrequency vectors.
     * @return The Doppler-shifted frequency (Hz).
     */
    Hz computeDopplerFrequency(const IRadio *receiverRadio, const ITransmission *transmission) const;
    
    virtual std::ostream& printToStream(std::ostream& stream, int level, int evFlags = 0) const override;
    virtual W computeReceptionPower(const IRadio *radio, const ITransmission *transmission, const IArrival *arrival) const override;
    virtual const IReception *computeReception(const IRadio *radio, const ITransmission *transmission, const IArrival *arrival) const override;
};

} // namespace channel

#endif /* CUSTOMPHYANALOGMODEL_H_ */
