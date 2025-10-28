/*
 ISC License

 Copyright (c) 2020, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */

#include "antennaPower.h"
#include <math.h>

/*! Constructor
*/
AntennaPower::AntennaPower(){
    this->basePowerNeed        = 0.0; //!< [W] base electrical power required to operate an antenna
    return;
}

AntennaPower::~AntennaPower(){
    return;
}

/*! This method is used to reset the module. Here variables are checked for correct values.
 */
void AntennaPower::customReset(uint64_t CurrentSimNanos)
{
    return;
}

/*! This method is used to read incoming antenna state message.
 */
bool AntennaPower::customReadMessages()
{
    AntennaOutMsgPayload statusMsg;

    //! - read in the power node use/supply messages
    bool antennaRead    = true;
    bool tempStatusRead = false;
    if(this->antennaSetStateInMsg.isLinked())
    {
        statusMsg           = this->antennaSetStateInMsg();
        tempStatusRead      = this->antennaSetStateInMsg.isWritten();
        this->antennaStatus = statusMsg;
        antennaRead         = antennaRead && tempStatusRead;
    }

    if (!antennaRead){
        bskLogger.bskLog(BSK_WARNING, "PowerAntenna unable to read antenna status message.");
    }

    return(antennaRead);
}

/*! Computes the antenna power load. Determines the netPower attribute in powerUsageSimMessage.
*/
void AntennaPower::evaluatePowerModel(PowerNodeUsageMsgPayload *powerUsage){
    // Read the input message to get the current antenna state
    this->customReadMessages();

    if (this->antennaStatus.antennaState == AntennaTypes::AntennaStateEnum::ANTENNA_OFF) {
        // Off
        powerUsage->netPower = 0.0 - this->basePowerNeed;
    } else if (this->antennaStatus.antennaState == AntennaTypes::AntennaStateEnum::ANTENNA_RX) {
        // Rx
        powerUsage->netPower = -this->antennaStatus.P_Rx - this->basePowerNeed;
    } else if (this->antennaStatus.antennaState == AntennaTypes::AntennaStateEnum::ANTENNA_TX) {
        // Tx
        powerUsage->netPower = -this->antennaStatus.P_Tx - this->basePowerNeed;
    } else if (this->antennaStatus.antennaState == AntennaTypes::AntennaStateEnum::ANTENNA_RXTX) {
        // RxTx
        powerUsage->netPower = -this->antennaStatus.P_Rx - this->antennaStatus.P_Tx - this->basePowerNeed;
    } else {
        bskLogger.bskLog(BSK_ERROR, "AntennaPower: Invalid antenna state.");
        powerUsage->netPower = 0.0 - this->basePowerNeed;
    }
}
