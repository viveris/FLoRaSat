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

package Global.Transceiver;

import inet.physicallayer.wireless.common.contract.packetlevel.IReceiver;

//
// Custom receiver for CSV-based PHY layer with C/N0-based decision logic
// Removes LoRa-specific collision detection and uses CSV-loaded C/N0 mappings
//
module CustomReceiver like IReceiver
{
    parameters:
        @class(transceiver::CustomReceiver);
        @signal[receptionCollision](type=bool);
        @statistic[numCollisions](title="Number of collisions"; source=count(receptionCollision); record=last);
        @statistic[numCN0Failures](title="Number of C/N0-based reception failures"; record=last);
        
		double energyDetection @unit(dBm);                  // no signal is detected at all below this reception power threshold (idle state)
        bool enableCollisions = default(true);             // If false, the receiver ignores all interference and only considers the desired signal's power for reception success
        bool enableCollisionOverlap = default(false);       // If true, the receiver considers temporal overlap of receptions for collision detection
        double minCollisionOverlap @unit(s) = default(0s);  // Minimum temporal overlap to count as a collision

        bool enableDoppler = default(false);                 // If true, the receiver accounts for Doppler shift in C/N0 calculations and reception decisions
        bool useInterferenceMap = default(true);          // If true, the receiver uses a relative interference map to adjust noise floor based on satellite position
        
        // normalizedLoad() parameters
        double normalizedLoad_txBwHz;
        double normalizedLoad_maxDoppShiftHz;
        double normalizedLoad_k;
        double normalizedLoad_n;
        double normalizedLoad_symb;

        // PerFromNormalizedLoad() parameters
        double perFromLoad_a;
        double perFromLoad_b;
        double perFromLoad_c;
        bool useLoadCn0PerCsv = default(false);          // If true, PER is read from load-vs-C/N0 CSV; otherwise average PER(load) polynomial is used
        string loadCn0PerMapFile = default("");         // Path to load-vs-PER-vs-C/N0 CSV file
        
        // Custom PHY parameters
        string cn0MapFile = default("");    // Path to C/N0-to-reception-rate CSV file
        double centerFrequency @unit(Hz);   // Center frequency for reception
        double bandwidth @unit(Hz);         // Bandwidth for reception
        
        string relativeInterferenceMapFile = default(""); // Path to relative interference map CSV file

        // Treatment Unit (PU) parameters (gateway only)
        int maxPUs;                  // Maximum number of simultaneous processing slots
        double cn0ThresholdForPU;  // Minimum C/N0 (dB-Hz) required to attempt reception
}
