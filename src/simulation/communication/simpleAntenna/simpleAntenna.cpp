/*
 ISC License

 Copyright (c) 2025, Departement of Engineering Cybernetics, NTNU, Norway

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

#include <iostream>
#include <cstring>
#include <math.h>
#include "simulation/communication/simpleAntenna/simpleAntenna.h"

//TODO calculate ground antenna pointing direction based on ground location normal vector and antenna orientation (this might has to be moved to link-budget)
//TODO Calculate ambient temperature for the ground antenna
//TODO Calculate ambient temerature for space antenna based on spacecraft position / eclipse (assume sensible absorbtion properties)
//TODO Calculate Sky brightness temperature for the ground antenna for angle (might has to be moved to link-budget)
//TODO Calculate Sky brightness temperature for space antenna based on antenna attitude

/*! This is the constructor for the module class.  It sets default variable
    values and initializes the various parts of the model */
SimpleAntenna::SimpleAntenna()
{
    // initialize module variables
    // Antenna configuration and state
    std::strcpy(this->antennaID, "");                                 // --        Antenna identifier
    this->environment  = {};                                          // [-]       Antenna environment of antenna 0: SPACE, 1: GROUND
    this->antennaState = AntennaTypes::AntennaStateEnum::ANTENNA_OFF; // [-]       Antenna state (OFF, RX, TX, RXTX, UNKNOWN) (default OFF)
    // Antenna Properties
    this->frequency    = {2.2e9};                                     // [Hz]      Antenna operating frequency (default 2.2 GHz -> S-band)
    this->B            = {5.0e6};                                     // [Hz]      Antenna frequency bandwidth (default 5 MHz)
    this->GdB          = 20;                                          // [dB]      Antenna gain (default 20 dBi --> gain of 100 in linear scale)
    this->k            = {1};                                         // [-]       Beamwidth asymetry ratio "k = HPBW_az / HPBW_el" (default 1 --> symmetric beam)
    this->HPBW         = {};                                          // [rad]     Half-power beamwidth in azimuth and elevation
    this->P_Tx         = {10};                                        // [W]       Transmit power (default 10 W)
    this->P_Rx         = {0.1};                                       // [W]       Receive power  (default 0.1 W)
    this->T_E          = 50.0;                                        // [K]       Equivalent noise temperature (default 50K)
    this->P_N          = {};                                          // [W]       Noise power of the antenna
    this->eta_r        = 0.5;                                         // [-]       Antenna radiation efficiency (default 0.5)
    // Antenna performance metrics
    this->P_eirp_dB    = {};                                          // [dB]      Equivalent isotropically radiated power (EIRP) (determined at initialization)
    this->G_TN         = {};                                          // [dB/K]    Antenna gain over system noise temperature (G/T_N)
    // Antenna enviroment properties
    this->T_Ambient    = {-1};                                        // [K]       Ambient temperature (calculated if not provided by user)
    // Antenna position and orientation
    this->r_AN_N       = Eigen::Vector3d::Zero();                     // [-]       Antenna position in N frame
    this->sigma_NA     = Eigen::MRPd::Identity();                     // [-]       Antenna orientation in N frame
    this->v_AN         = Eigen::Vector3d::Zero();                     // [-]       Antenna velocity in N frame (stub, future use)
    this->dcm_NA       = Eigen::Matrix3d::Identity();                 // [-]       DCM from Antenna {A} to Inertial {N} frame
    // SPACE
    this->r_AB_B       = Eigen::Vector3d::Zero();                     // [m]       Antenna position relative to body frame    (default aligned with body)
    this->sigma_BA     = Eigen::MRPd::Identity();                     // [-]       Antenna orientation relative to body frame (default aligned with body)
    // GROUND
    this->r_AP_N       = Eigen::Vector3d::Zero();                     // [m]       Position of the antenna wrt to the celestial body frame {P} (used for ground antennas only)
    this->r_AP_P       = Eigen::Vector3d::Zero();                     // [m]       Position of the antenna wrt to the celestial body frame {P} decomposed in {P} (used for ground antennas only)
    this->nhat_LP_N    = Eigen::Vector3d::Zero();                     // [-]       Surface normal vector from the target location in inertial coordinates (used for ground antennas only)
}

/*! This method is used to reset the module and checks that required input messages are connected.
*/
void SimpleAntenna::Reset(uint64_t CurrentSimNanos)
{
    // check that required input messages are connected
    if (!this->scStateInMsg.isLinked() && !this->groundStateInMsg.isLinked()) {
        // Antenna is NOT connected to ground or spacecraft (needs to be connected to one)
        bskLogger.bskLog(BSK_ERROR, "Neither SimpleAntenna.scStateInMsg nor SimpleAntenna.groundState was linked.");
    }
    if (this->scStateInMsg.isLinked() && this->groundStateInMsg.isLinked()) {
        // Antenna is connected to BOTH ground and spacecraft (needs to be connected to only one)
        bskLogger.bskLog(BSK_ERROR, "Both SimpleAntenna.scStateInMsg and SimpleAntenna.groundState were linked. Please link only one to define the environment.");
    }
    if (!this->antennaSetStateInMsg.isLinked()) {
        // Antenna state message is NOT linked -> Antenna remains OFF and cannot be switched on! (warning only)
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna.antennaSetStateInMsg was not linked (Antenna is by default OFF you wont be able to change this).");
    }
    if (!this->spicePlanetStateInMsg.isLinked()) {
        // Sun data message is NOT linked -> space background temperature is uniform (warning only)
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna.spicePlanetStateInMsg was not linked => Space background temperature is set to uniform temperature.");
    }

    // Sanity checks (make sure the following parameters are set: G, P_Tx)
    if (this->GdB <= 1e-6) {  // TODO check for valid gain range?
        bskLogger.bskLog(BSK_ERROR, "SimpleAntenna antenna gain GdB [dB] is invalid. It must be greater than or equal to 0 dB. Setting to default value of 20 dB.");
        this->GdB = 20.0;
    }
    if (this->P_Tx <= 1e-6) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna transmit power P_Tx [W] is not set => Communication may not be established with this power level.");
    }
    // Warn the user if the following parameters are not set: frequency, B, k, P_Rx
    if (this->frequency <= 1e-6) { // TODO check for valid frequency range?
        bskLogger.bskLog(BSK_ERROR, "SimpleAntenna operating frequency [Hz] is not set. Setting to default value for S-band (2.35 GHz).");
        this->frequency = 2.35e9; // Set default frequency to 2.35 GHz
    }
    if (this->B <= 1e-6) { // TODO check for valid bandwidth range?
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna bandwidth B [Hz] is not set or too small. Setting to default value of 5 MHz.");
        this->B = 5.0e6;          // Set default bandwidth to 5 MHz
    }
    if (this->k >= 5 || this->k <= 0.5) { // TODO add reasoning for this
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna antenna HPBW ratio (k) is invalid, must be between 0.2 and 5.0. Setting to default value of 1.0.");
        this->k = 1.0;
    }
    if (this->P_Rx <= 1e-6) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna receive power P_Rx [W] set to < 10^-6 => Recieving data, the antenna will not draw power!");
    }

    // initialize antenna environment
    this->initializeAntenna();
}

void SimpleAntenna::initializeAntenna()
{
    // Calculate HPBW_el && HPBW_az based on k and G
    if (this->GdB == 0) {  //TODO Sanity check done this can be removed
        // Isotropic antenna (HPBW not defined)
        this->HPBW = {-1, -1};
    } else if (this->GdB > 0) {
        double gain_lin = pow(10, this->GdB / 10);                                      // linear scale gain
        double HPBW_el  = sqrt((log(2) * 16 * this->eta_r) / (gain_lin * this->k));     // [rad] // TODO derive equation in documentation
        double HPBW_az  = this->k * HPBW_el;                                            // [rad]
        this->HPBW      = {HPBW_az, HPBW_el};
    } else {
        // robustness (unreachable)
        bskLogger.bskLog(BSK_ERROR, "SimpleAntenna antenna gain G [dB] is invalid (negative)");
    }

    // Calculate antenna EIRP
    this->P_eirp_dB = 10 * log10(this->P_Tx) + 10 * log10(this->eta_r) + this->GdB;

    // Determine environment (SPACE or GROUND)
    // Check if groundMsg or Spacecraft is linked
    if (this ->scStateInMsg.isLinked() && !this->groundStateInMsg.isLinked()) {
        this->environment = AntennaTypes::EnvironmentType::ENVIRONMENT_SPACE; // Space
    } else if (this->groundStateInMsg.isLinked() & !this->scStateInMsg.isLinked()) {
        this->environment = AntennaTypes::EnvironmentType::ENVIRONMENT_EARTH; // Ground
    } else {
        // Error condition
        bskLogger.bskLog(BSK_ERROR, "SimpleAntenna: Unable to determine environment. Please link either GroundState or scState message, not both.");
        this->environment = AntennaTypes::EnvironmentType::_ENVIRONMENT_UNKNOWN; // Unknown
    }
}

/*! This is the main method that gets called every time the module is updated.  Provide an appropriate description.
*/
void SimpleAntenna::UpdateState(uint64_t CurrentSimNanos)
{
    this->readInputMessages();                       // read in the input messages
    this->calculateAntennaPositionAndOrientation();  // calculate antenna position and attitude in {N} frame
    this->calculateAntennaNoise();                   // calculate antenna noise temperature
    this->writeOutputMessages(CurrentSimNanos);      // write the output messages
}

void SimpleAntenna::readInputMessages()
{
    if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_SPACE) {
        // Space environment
        this->scState = this->scStateInMsg();
    } else if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_EARTH) {
        // Ground environment
        this->groundState = this->groundStateInMsg();
    }
    this->antennaStateMsg = this->antennaSetStateInMsg();
    this->antennaState    = static_cast<AntennaTypes::AntennaStateEnum>(this->antennaStateMsg.antennaState);
}

void SimpleAntenna::writeOutputMessages(uint64_t CurrentSimNanos)
{
    this->populateOutputMsg(&this->antennaPhysicalState);
    this->antennaOutMsg.write(&this->antennaPhysicalState, this->moduleID, CurrentSimNanos); // write antenna state message
}

    double SimpleAntenna::getBrightnessTemperatureFromData(const std::string& celestialBody, double frequency)
    {
        // Static data structure to hold brightness temperature data
        static std::vector<CelestialBodyData> brightnessData;
        static bool isDataLoaded = false;
        struct BrightnessDataPoint {
        double frequency_Hz;
        double brightnessTemp_K;
        bool isLowerBound;  // true if this is a lower bound frequency
        std::string notes;
    };

    struct CelestialBodyData {
        std::string name;
        std::vector<BrightnessDataPoint> dataPoints;
    };


    if (!isDataLoaded) {
        // Initialize brightness temperature data
        // This matches the structure from your JSON file

        // Sun data
        brightnessData.push_back({
            "Sun",
            {
                {5e7, 1e6, true, "Solar radio emission varies with activity"},
                {2e8, 1e6, true, "Approx 1e6 K between 50 MHz and 200 MHz"},
                {1e10, 1e4, true, "Solar radio emission varies with activity"}
            }
        });

        // Moon data
        brightnessData.push_back({
            "Moon",
            {
                {1e6, 280.0, true, "Consider full moon brightness temperature (new moon ~ 140 K)"},
                {1e9, 230.0, false, "Average brightness temperature"}
            }
        });

        // Earth data
        brightnessData.push_back({
            "Earth",
            {
                {1e0, 150.0, true, "Educated guess from ITU-R P.372-17 Figure 6 and 7"}
            }
        });

        // Galactic Background data
        brightnessData.push_back({
            "GalacticBackground",
            {
                {1e5, 10.0, true, "Average brightness temperature of the galactic background"}
            }
        });

        isDataLoaded = true;
    }

    // Find the celestial body
    auto bodyIt = std::find_if(brightnessData.begin(), brightnessData.end(),
        [&celestialBody](const CelestialBodyData& data) {
            return data.name == celestialBody;
        });

    if (bodyIt == brightnessData.end()) {
        // Celestial body not found
        return 0.0;
    }

    // Find appropriate temperature based on frequency
    const auto& dataPoints = bodyIt->dataPoints;

    // Sort data points by frequency for interpolation (if needed)
    auto sortedPoints = dataPoints;
    std::sort(sortedPoints.begin(), sortedPoints.end(),
        [](const BrightnessDataPoint& a, const BrightnessDataPoint& b) {
            return a.frequency_Hz < b.frequency_Hz;
        });

    // Simple lookup/interpolation logic
    // For lower bound frequencies, find the appropriate range
    for (size_t i = 0; i < sortedPoints.size(); ++i) {
        if (i == sortedPoints.size() - 1) {
            // Last point - if frequency is above this, use this temperature
            if (frequency >= sortedPoints[i].frequency_Hz) {
                return sortedPoints[i].brightnessTemp_K;
            }
        } else {
            // Check if frequency falls between current and next point
            if (frequency >= sortedPoints[i].frequency_Hz &&
                frequency < sortedPoints[i + 1].frequency_Hz) {

                // Could do interpolation here if desired
                // For now, just return the temperature of the lower bound
                return sortedPoints[i].brightnessTemp_K;
            }
        }
    }

    // If frequency is below the lowest point, return the first temperature
    if (!sortedPoints.empty() && frequency < sortedPoints[0].frequency_Hz) {
        return sortedPoints[0].brightnessTemp_K;
    }

    return 0.0; // Default if no suitable data found
}

/* Calculate sky temperature based on environmental parameters
*/
double SimpleAntenna::calculateTsky()
{
    /* NOTE: This is a simplified model for sky brightness temperature calculation
             Neglected are: - Noise do to lightning and other static electrical discharges,
                            - Man-made noise
                            - Solar activity variations (consider only worst case / highest solar activity)
    */
    double          azimuth, elevation;
    double          T_sun, T_earth, T_moon, T_background = 0.0; // [K] Brightness temperature of celestial bodies initialized to zero
    Eigen::Vector3d r_CelN_A, r_CelA_A;
    Eigen::Vector3d n_A_A = Eigen::Vector3d::UnitZ(); // antenna boresight in antenna frame
    if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_SPACE) {
        // Space based antenna
        if (this->spicePlanetStateInMsg.isLinked()) {
            // 1: Get antenna pointing direction in inertial frame, and antenna field of view (based on HPBW)
            // 2: Get celestial body position relative to spacecraft (from spice)
            // 3: Find what is in the field of view of the antenna (based on antenna pointing direction and HPBW)
            // TODO: Yumeka is working on this
            if (this->frequency > 2e9 || this->frequency < 1e11) { // Frequency used > 2 GHz
                // =>assume only sun and CMB contribute to sky brightness temperature (rest is neglectable according to ITU-R P.372-17 4.1)
                // T_sun        = SimpleAntenna::getBrightnessTemperatureFromData("Sun",   this->frequency); // [K] Get sun brightness temperature from data file
                // T = 24,207 * f^(-0.92) + 5,400 K  0.1 GHz < f ≤ 100 GHz
                T_sun = 24.207 * pow(this->frequency, -0.92) + 5400.0; // [K] Approximation from ITU-R P.372-17 Figure 10, quiet sun
                // 2 area model (better accuracy)
                // For f < 5 GHz:   T_sun = 28,056 × f^(-0.86)  [K]
                // For f ≥ 5 GHz:   T_sun = 11,811 × f^(-0.12)  [K]
                T_moon       = 0.0; // Neglected at this frequency
                T_earth      = 0.0; // Neglected at this frequency
                T_background = SimpleAntenna::getBrightnessTemperatureFromData("Sun",   this->frequency) + CMB_TEMPERATURE;
                // T = 596 × f^(-1.85) K  0.1 GHz (1e8) ≤ f ≤ 10 GHz (1e10)
                // T_gal = 510 / f²  [K] 0.1 GHz (1e8) ≤ f ≤ 2 GHz (2e9)
                // T_gal = 3 K          f > 2 GHz (2e9)
            } else if (this->frequency <= 2e9) {                     // Frequency used <= 2 GHz
                // Assume galactic background radiation, sun, earth, moon and CMB contribute to sky brightness temperature
                T_sun        = SimpleAntenna::getBrightnessTemperatureFromData("Sun",   this->frequency);   // [K] Get sun brightness temperature from data file
                T_moon       = SimpleAntenna::getBrightnessTemperatureFromData("Moon",  this->frequency);   // [K] Get moon brightness temperature from data file
                T_earth      = SimpleAntenna::getBrightnessTemperatureFromData("Earth", this->frequency);   // [K] Get earth brightness temperature from data file
                T_background = CMB_TEMPERATURE; // [K] Cosmic Microwave Background temperature
            }

            // 1: If this->frequency > 2 GHz,
            //     ==>assume only sun and CMB contribute to sky brightness temperature (rest is neglectable ITU-R P.372-17 4.1)
            //     ==> T_b = 10^b * f^m
            //     ==> T_gal = 10^(-0.315579335781) * f^(-2.6332944) // TODO recheck this -> AI found T_gal = 400.0 * (f / 1)
            // 2: If this->frequency <= 2 GHz, assume galactic background radiation, sun, earth, moon and CMB contribute to sky brightness temperature
            //     ==> Calculate contribution from Moon, Earth and Sun based on spice data (position)
            //     ==> Calculate the from Haslam map at 408 MHz and scale to frequency of interest (ITU-R P.372-17 eq: 16)
            //     ==> T_b = T_b_408MHz * (f / 408e6)^-2.7 + T_CMB
            //     ==> Add contribution from Earth and Moon and sun if in view

            double T_b = 33.0; // [K] Sky brightness temperature at 408 MHz due to galactic background radiation TODO TEMP
            // Background radiation from frequency (ITU-R P.372-17, eq: 16)
            double T_sky_background = T_b * pow((this->frequency / 408e6), -CMB_TEMPERATURE) + CMB_TEMPERATURE; // [K] Sky brightness temperature due to galactic background radiation

            // Check if Earth is in view
            // Background radiation from earth (ITU-R P.372-17, eq: 14)
//            double T_earth_background = epsilon_earth * T_earth + rho_earth * T_atm; // [K] Sky brightness temperature due to earth radiation

            // Check if Moon is in view
            return T_sky_background; // + T_earth_background + T_moon; // [K] Total sky brightness temperature
            // TODO future expansion
            // 1: Calculate how much (solid angle) of the antenna FOV is occupied by celestial body(s)
            // 2: Get the temperature of the celestial body(s) (from spice or constant?)
            // 3: Intgrate of the FOV to get T_sky

            // NOTE: Get the flux density S(f) from spice for more accurate calculation
            //       Haslam map at 408 MHz can be used to estimate sky background radiation
            //       S(f) = S_408MHz * (f / 408e6)^-beta  [Jy]  (typical spectral index 0.7 = -0.7 for synchrotron radiation)
            //       Brightness temperature T_B = (c^2 / (2*k_B*f^2)) * S(f)/Omega
            //       Source for brightness temp: https://casaguides.nrao.edu/index.php/Solar_System_Models_in_CASA_4.0
        } else {                             // Spice message is NOT linked
            // Sky brightness temperature uniform (Ground antenna pointing direction is determined in "link-budget" module)
            T_sky = T_background;  // Cosmic Microwave Background temperature + 100K for other background sources (earth / sun / moon / distance celestial bodies)
        }
    } else if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_EARTH) {
        // Ground based antenna
        T_sky = CMB_TEMPERATURE + 286.0; // Simplified model (TODO, improve and make it dependent on pointing direction)
        // Potential imporvement: Introduce antenna pointing direction for ground based antennas
        // T_sky = T_CMB + T_atm (1 - exp(-tau_0 / sin(elevation))) tau_0 = zenith optical depth (depends on frequency and atmospheric conditions)
    }
    return T_earth + T_moon + T_sun + T_background;
}

double SimpleAntenna::calculateTambient()
{
    double T_Ambient;
    if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_SPACE) {
        // Space environment
        T_Ambient = 200.0; // [K]  TODO improve with "eclipse" conditions based on sun/earth/moon position
    } else if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_EARTH) {
        // Ground environment
        double altitude = sqrt(this->groundState.r_LP_N[0] * this->groundState.r_LP_N[0] +
                               this->groundState.r_LP_N[1] * this->groundState.r_LP_N[1] +
                               this->groundState.r_LP_N[2] * this->groundState.r_LP_N[2]) - REQ_EARTH; // [m] Altitude above spherical Earth surface
        // ITU-R P.835-6 eq. 1 (assumption altitude of ground station always < 11 km) | TODO: Update with ITU library once available
        T_Ambient       = 288.15 - 0.0065 * altitude;                                                  // [K] Ambient temperature based on altitude (ISA)
    }
    return T_Ambient;
}

void SimpleAntenna::populateOutputMsg(AntennaOutMsgPayload *output)
{
    std::strncpy(output->antennaID, this->antennaID, sizeof(output->antennaID));
    output->environment    = static_cast<uint32_t>(this->environment);
    output->antennaState   = static_cast<uint32_t>(this->antennaState);
    output->frequency      = this->frequency;
    output->B              = this->B;
    output->HPBW_az        = this->HPBW[0];
    output->HPBW_el        = this->HPBW[1];
    output->P_Tx           = this->P_Tx;
    output->P_Rx           = this->P_Rx;
    output->GdB            = this->GdB;
    output->P_N            = this->P_N;
    output->P_eirp_dB      = this->P_eirp_dB;
    output->G_TN           = this->G_TN;
    output->T_Ambient      = this->T_Ambient;
    output->r_AN_N[0]      = this->r_AN_N[0];
    output->r_AN_N[1]      = this->r_AN_N[1];
    output->r_AN_N[2]      = this->r_AN_N[2];
    output->sigma_NA[0]    = this->sigma_NA.x();
    output->sigma_NA[1]    = this->sigma_NA.y();
    output->sigma_NA[2]    = this->sigma_NA.z();
    output->v_AN[0]        = this->v_AN[0];
    output->v_AN[1]        = this->v_AN[1];
    output->v_AN[2]        = this->v_AN[2];
    if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_SPACE) {
        // Space set amb Temperature only
        output->r_AP_N[0]   = 0.0;
        output->r_AP_N[1]   = 0.0;
        output->r_AP_N[2]   = 0.0;
        output->r_AP_P[0]   = 0.0;
        output->r_AP_P[1]   = 0.0;
        output->r_AP_P[2]   = 0.0;
        output->nhat_LP_N[0]= 0.0;
        output->nhat_LP_N[1]= 0.0;
        output->nhat_LP_N[2]= 0.0;
    } else if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_EARTH) {
        // Ground set all environment properties
        output->r_AP_N[0]   = this->r_AP_N[0];
        output->r_AP_N[1]   = this->r_AP_N[1];
        output->r_AP_N[2]   = this->r_AP_N[2];
        output->r_AP_P[0]   = this->r_AP_P[0];
        output->r_AP_P[1]   = this->r_AP_P[1];
        output->r_AP_P[2]   = this->r_AP_P[2];
        output->nhat_LP_N[0]= this->nhat_LP_N[0];
        output->nhat_LP_N[1]= this->nhat_LP_N[1];
        output->nhat_LP_N[2]= this->nhat_LP_N[2];
    } else {
        // Raise error (should not happen due to checks in Reset)
        bskLogger.bskLog(BSK_ERROR, "SimpleAntenna: Unable to populate output message due to unknown environment.");
    }
}

void SimpleAntenna::calculateAntennaPositionAndOrientation()
{
    if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_SPACE) {
        // SPACE environment
        // Calculate the antenna position in N frame
        Eigen::MRPd     sigma_BN  = cArray2EigenMRPd(this->scState.sigma_BN);           // Convert c-array to Eigen MRP
        Eigen::Matrix3d dcm_NB    = sigma_BN.toRotationMatrix().transpose();            // Calculate DCM_NB from MRP_BN
        Eigen::Vector3d r_AB_N    = dcm_NB * this->r_AB_B;                              // Antenna position on SC decomposed in N-frame:         r_AB_N = dcm_NB * r_AB_B
        Eigen::Vector3d r_BN_N    = cArray2EigenVector3d(this->scState.r_BN_N);         // Convert c-array to Eigen Vector3d
        this->r_AN_N              = r_BN_N + dcm_NB * this->r_AB_B;                     // Antenna position in N-frame, decomposed in N-frame:   r_AN_N = r_AB_N + r_BN_N

        // Calculate the antenna orientation in N frame
        this->dcm_NA              = dcm_NB * this->sigma_BA.toRotationMatrix();         // DCM from A-frame to N-frame:   dcm_AN = dcm_NB * dcm_BA
        this->sigma_NA            = eigenC2MRP(this->dcm_NA);                           // Convert DCM to MRP

        // Calculate the antenna velocity in the N frame (stub )
        this->v_AN = cArray2EigenVector3d(this->scState.v_BN_N);                        // antenna velocity in N-frame (assumed same as spacecraft velocity)
    } else if (this->environment == AntennaTypes::EnvironmentType::ENVIRONMENT_EARTH) {
        // GROUND environment
        // Antenna position and orientation are defined in the groundState message
        this->r_AN_N   = cArray2EigenVector3d(this->groundState.r_LN_N);                // Antenna position in N frame
        this->v_AN     = Eigen::Vector3d::Zero();                                       // TODO groundState message does not have velocity yet should be velocity of ground station in N frame

        this->r_AP_N   = cArray2EigenVector3d(this->groundState.r_LP_N);                // Antenna position in P frame
    }
}

void SimpleAntenna::calculateAntennaNoise()
{
    // Calculate antenna noise temperature based on T_sky && T_Ambient
    double T_sky, T_Ambient;
    T_sky = SimpleAntenna::calculateTsky();
    if (this->T_Ambient == -1) {
        // T_Ambient not set by user -> calculate T_Ambient based on environment
        T_Ambient =SimpleAntenna::calculateTambient();
    } else {
        // T_Ambient set by user
        T_Ambient = this->T_Ambient;
    }
    double T_ant = (1 - this->eta_r) * T_Ambient + T_sky; // Antenna noise temperature
    double T_S   = this->T_E + T_ant;                     // System noise temperature
    this->P_N    = K_BOLTZMANN * T_S * this->B;           // [W] Noise power

    // Calculate antenna G/T_N
    this->G_TN = this->GdB - 10 * log10(T_S);               // [dB/K] Antenna gain over system noise temperature
}

/*******************/
/***** Setters *****/
/*******************/
void SimpleAntenna::setAntennaName(const char* name) {
    strncpy(this->antennaID, name, sizeof(this->antennaID) - 1);
    this->antennaID[sizeof(this->antennaID) - 1] = '\0';  // Ensure null-termination
}

void SimpleAntenna::setAntennaState(AntennaTypes::AntennaStateEnum var) {
    if (var < AntennaTypes::AntennaStateEnum::ANTENNA_OFF || var > AntennaTypes::AntennaStateEnum::ANTENNA_RXTX) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid antenna state. Value must be between 0 (Off), 1 (Rx), 2 (Tx), 3 (RxTx). Setting to OFF (0).");
        this->antennaState = AntennaTypes::AntennaStateEnum::ANTENNA_OFF;
        return;
    }
    this->antennaState = var;  // [-] antenna state: 0: off, 1: Rx, 2: Tx, 3: RxTx
}
void SimpleAntenna::setAntennaGain_dB(double var) {
    if (var < 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid antenna gain G[dB]. Value must be non-negative. Setting to default value of 0 dB (omnidirectional antenna).");
        this->GdB = 0;
        return;
    }
    this->GdB = var;             // [dB] antenna gain
}
void SimpleAntenna::setAntennaFrequency(double var) {
    if (var <= 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid antenna frequency [Hz]. Value must be positive. Setting to default value of 3e9 Hz (S-band).");
        this->frequency = 3e9;
        return;
    }
    this->frequency = var;     // [Hz] antenna operating frequency
}
void SimpleAntenna::setAntennaHpbwRatio(double var) { // TODO check if HPBW can be used to calculate G for non-isotropic antennas
    if (var <= 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid antenna HPBW ratio. Value must be positive. Setting to default value of 1.0.");
        this->k = 1.0;
        return;
    }
    this->k = var;
}
void SimpleAntenna::setAntennaP_Tx(double var) {
    if (var < 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid transmit power P_Tx [W]. Value must be non-negative. Setting to default value of 100 W.");
        this->P_Tx = 100;
        return;
    }
    this->P_Tx = var;          // [W] transmit power
}
void SimpleAntenna::setAntennaP_Rx(double var) {
    if (var < 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid receive power P_Rx [W]. Value must be non-negative. Setting to default value of 10 W.");
        this->P_Rx = 10;
        return;
    }
    this->P_Rx = var;          // [W] receive power
}
void SimpleAntenna::setAntennaBandwidth(double var) {
    if (var <= 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid bandwidth B [Hz]. Value must be positive. Setting to default value of 30 MHz. (typical for S-band)");
        this->B = 30e6;
        return;
    }
    this->B = var;             // [Hz] antenna frequency bandwidth
}
void SimpleAntenna::setAntennaRadEfficiency(double var) {
    if (var < 0 || var > 1) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid antenna radiation efficiency eta_r. Value must be between 0 and 1. Setting to default value of 1.0.");
        this->eta_r = 1.0;
        return;
    }
    this->eta_r = var;         // [-] antenna radiation efficiency
}
void SimpleAntenna::setAntennaEnvTemperature(double var) {
    if (var < 0) {
        bskLogger.bskLog(BSK_WARNING, "SimpleAntenna: Attempting to set invalid environment temperature T_Ambient [K]. Value must be non-negative. Setting to default value of 100 K.");
        this->T_Ambient = -1; // TODO improve default value
        return;
    }
    this->T_Ambient = var;
}
void SimpleAntenna::setAntennaPositionBodyFrame(Eigen::Vector3d var) {
    this->r_AB_B = var;
}
void SimpleAntenna::setAntennaOrientationBodyFrame(Eigen::MRPd var) {
    this->sigma_BA = var;
}
