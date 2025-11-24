/*
 ISC License

 Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado Boulder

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


#ifndef SIMPLEANTENNA_H
#define SIMPLEANTENNA_H

#include <vector>
#include <stdint.h>
#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include "architecture/utilities/haslamBackgroundRadiation.h"

#include "../_GeneralModuleFiles/AntennaDefinitions.h"
#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/SCStatesMsgPayload.h"
#include "architecture/msgPayloadDefC/GroundStateMsgPayload.h"
#include "architecture/msgPayloadDefC/antennaStateMsgPayload.h"
#include "architecture/msgPayloadDefC/PowerNodeUsageMsgPayload.h"
#include "architecture/msgPayloadDefC/SpicePlanetStateMsgPayload.h"
#include "architecture/msgPayloadDefC/AntennaOutMsgPayload.h"


//#include "simulation/power/_GeneralModuleFiles/powerNodeBase.h"

#include "architecture/utilities/bskLogging.h"

/*! @brief This module describes how the simple antenna model operates within the simulation environment.The purpose of this module is to provide a basic representation of antenna behavior for spacecraft communication systems.The antenna is based on a simple model (2D Gaussian beam pattern). The user is able to set gain, HPBW (elevation and azimuth), Tx and Rx power demand, radiation efficiency, bandwidth, noise temperature.If the antenna is in ground environment, atmospheric losses are computed based on the ITU-R P.676-12 model.In this case the user is able to set ambient pressure, temperature, humidity, oxygen and water vapor partial pressures (default values according to ISA).
 */
class SimpleAntenna: public SysModel {
public: //Functions
    SimpleAntenna();
    ~SimpleAntenna() = default;
    void Reset(uint64_t CurrentSimNanos);

    /** Getters **/
    /** getter for `antennaID` property */
    const char* getAntennaID() const {return this->antennaID;}
    /** getter for `environment` property (space, ground, unknown) */
    AntennaTypes::EnvironmentType getAntennaEnvironment() const {return this->environment;}
    /** getter for `antennaState` property (off, Rx, Tx, RxTx) */
    AntennaTypes::AntennaStateEnum getAntennaState() const {return this->antennaState;}
    /** getter for `frequency` property */
    double getAntennaFrequency() const {return this->frequency;}
    /** getter for `B` property (bandwidth) */
    double getAntennaBandwidth() const {return this->B;}
    /** getter for `GdB` property */
    double getAntennaGdB() const {return this->GdB;}
    /** getter for HPBW ratio, k **/
    double getAntennaHpbwRatio() const {return this->k;}
    /** getter for `HPBW` property */
    std::vector<double> getAntennaHPBW() const {return this->HPBW;}
    /** getter for `P_Tx` property */
    double getAntennaP_Tx() const {return this->P_Tx;}
    /** getter for `P_Rx` property */
    double getAntennaP_Rx() const {return this->P_Rx;}
    /** getter for `T_E` property (equivalent noise temperature) */
    double getT_E() const {return this->T_E;}
    /** get antenna noise power P_N **/
    double getAntennaNoisePower() const {return this->P_N;}
    /** getter for `eta_rad` property (radiation efficiency) */
    double getAntennaRadEfficiency() const {return this->eta_r;}
    /** getter for `P_eirp_dB` property (effective isotropic radiated power)*/
    double getP_eirp_dB() const {return this->P_eirp_dB;}
    /** getter for `G_TN` property (antenna gain over system noise temperature)*/
    double getG_TN() const {return this->G_TN;}
    /** getter for `T_Ambient` property (ambient temperature) */
    double getAntennaEnvTemperature() const {return this->T_Ambient;}
    /** get antenna position in N frame **/
    Eigen::Vector3d getAntennaPositionInertialFrame() const {return this->r_AN_N;}
    /** get antenna orientation in N frame **/
    Eigen::MRPd getAntennaOrientationInertialFrame() const {return this->sigma_AN;}
    /** get antenna velocity in N frame **/
    Eigen::Vector3d getAntennaVelocityInertialFrame() const {return this->v_AN;}
    /** getter for `r_AB_B` property (antenna position to SC hub)*/
    Eigen::Vector3d getAntennaPositionBodyFrame() const {return this->r_AB_B;}
    /** getter for `sigma_AB` property (antenna orientation to SC hub)*/
    Eigen::MRPd getAntennaOrientationBodyFrame() const {return this->sigma_AB;}
    /** get antenna position wrt to celestial body decomposed in {N}-frame **/
    Eigen::Vector3d getAntennaPositionCelestialBodyInertialFrame() const {return this->r_AP_N;}
    /** get antenna position wrt to celestial body decomposed in {P}-frame **/
    Eigen::Vector3d getAntennaPositionCelestialBodyPlanetFrame() const {return this->r_AP_P;}
    /** get surface normal vector from target location in inertial coordinates **/
    Eigen::Vector3d getAntennaTargetLocationNormalInertialFrame() const {return this->nhat_LP_N;}
    /** getter for `useHaslamMap` property */
    bool getUseHaslamMap() const {return this->useHaslamMap;}

    //Setters
    /** setter for `antennaState` property */
    void setAntennaName(const char*);
    void setAntennaState(AntennaTypes::AntennaStateEnum);
    /** setter for `GdB` property */
    void setAntennaGain_dB(double);
    /** setter for frequency property */
    void setAntennaFrequency(double);
    /** setter for `HPBW ratio` "k" property */
    void setAntennaHpbwRatio(double);
    /** setter for `P_Tx` property */
    void setAntennaP_Tx(double);
    /** setter for `P_Rx` property */
    void setAntennaP_Rx(double);
    /** setter for `B` property */
    void setAntennaBandwidth(double);
    /** setter for `eta_rad` property */
    void setAntennaRadEfficiency(double);
    /** setter for `T_Ambient` property */
    void setAntennaEnvTemperature(double);
    /** setter for `r_AN_N` property */
    void setAntennaPositionBodyFrame(Eigen::Vector3d);
    /** setter for `sigma_AB` property */
    void setAntennaOrientationBodyFrame(Eigen::MRPd);
    /** setter for `useHaslamMap` property */
    void setUseHaslamMap(bool);

private:
    void initializeAntenna();
    void UpdateState(uint64_t CurrentSimNanos);
    void readInputMessages();
    void writeOutputMessages(uint64_t CurrentSimNanos);
    double calculateTsky();
    double calculateTambient();
    void populateOutputMsg(AntennaOutMsgPayload *msgBuffer);
    void calculateAntennaPositionAndOrientation();
//    void calculateAntennaVelocity();
    void calculateAntennaNoise();

public:
    // Input Messages
    ReadFunctor<SCStatesMsgPayload>         scStateInMsg;          //!< [-] sc input state message
    ReadFunctor<GroundStateMsgPayload>      groundStateInMsg;      //!< ground state
    ReadFunctor<AntennaStateMsgPayload>     antennaSetStateInMsg;  //!< setting antenna to [off / Rx / Tx / RxTx]
    ReadFunctor<SpicePlanetStateMsgPayload> spicePlanetStateInMsg; //!< [-] sun data input message

    // Variables to store (input) message data
    SCStatesMsgPayload                      scState;               //!< [-] Module variable where the input State Data message is stored
    GroundStateMsgPayload                   groundState;           //!< ground state
    AntennaStateMsgPayload                  antennaStateMsg;       //!< antenna output message
    SpicePlanetStateMsgPayload              spicePlanetStateMsg;   //!< [-] Module variable where the input Sun Data message is stored

    // Output Messages
    Message<AntennaOutMsgPayload>           antennaOutMsg;         //!< output msg description

    // Variables to store (output) message data
    AntennaOutMsgPayload                    antennaPhysicalState;  //!< output msg description

    BSKLogger                               bskLogger;             //!< BSK Logging

private:
    char antennaID[20];                          //!< --      Antenna identifier
    AntennaTypes::EnvironmentType environment;   //!< [-]     Antenna environment of antenna 0: space, 2: ground
    AntennaTypes::AntennaStateEnum antennaState; //!< [-]     Antenna state: 0: off, 1: Rx, 2: Tx, 3: RxTx
    double frequency;                            //!< [Hz]    Antenna operating frequency (center frequency)
    double B;                                    //!< [Hz]    Antenna bandwidth
    double GdB;                                  //!< [dB]    Antenna gain (default 20 dBi --> gain of 100 in linear scale)
    double k;                                    //!< [-]     Elliptical Gaussian beamwidth ratio: k = HPBW_az / HPBW_el
    std::vector<double> HPBW;                    //!< [rad]   Half-power beamwidth in azimuth and elevation
    double P_Tx;                                 //!< [W]     Transmit power
    double P_Rx;                                 //!< [W]     Receive power
    double T_E;                                  //!< [K]     Equivalent noise temperature (default 50K) => Contribution of receiver and other components
    double P_N;                                  //!< [W]     Antenna noise power
    double eta_r;                                //!< [-]     Antenna radiation efficiency (default 1.0)
    double P_eirp_dB;                            //!< [dB]    Equivalent isotropically radiated power
    double G_TN;                                 //!< [dB/K]  Antenna gain over system noise temperature
    double T_Ambient;                            //!< [K]     Ambient temperature (default ISA)
    Eigen::Vector3d r_AN_N;                      //!< [-]     Antenna position in N frame
    Eigen::MRPd     sigma_AN;                    //!< [-]     Antenna orientation in N frame
    Eigen::Vector3d v_AN;                        //!< [-]     Antenna velocity in N frame (stub, future use)
    Eigen::Vector3d r_AB_B;                      //!< [-]     Antenna position relative to body frame
    Eigen::MRPd     sigma_AB;                    //!< [-]     Antenna orientation relative to body frame
    Eigen::Vector3d r_AP_N;                      //!< [m]     Position of the antenna wrt to the celestial body frame {P} (used for ground antennas only)
    Eigen::Vector3d r_AP_P;                      //!< [m]     Position of the antenna wrt to the celestial body frame {P} decomposed in {P} (used for ground antennas only)
    Eigen::Vector3d nhat_LP_N;                   //!< [-]     Surface normal vector from the target location in inertial coordinates (used for ground antennas only)
    bool            useHaslamMap;                //!< [-]     Flag to use Haslam sky map data structure (slower but more accurate)
};
#endif
