/*
 ISC License

 Copyright (c) 2025, Departement of Engineering Cybernetics, NTNU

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


#ifndef ITU_ATMOSPHERE_H
#define ITU_ATMOSPHERE_H

#include <cmath>
#include <algorithm>

/*! @brief ITU-R P.835-2 Reference Standard Atmosphere Implementation
 *
 * This class implements the mean annual global reference atmosphere as specified
 * in ITU-R P.835-2 recommendation for calculating gaseous attenuation along Earth-space paths.
 * The class precomputes atmospheric properties at initialization and proviedes lookup values at runtime.
 */
class ItuAtmosphere {
public:
    ItuAtmosphere();
    ~ItuAtmosphere();

    // Static methods for accessing atmospheric properties during runtime
    static double getTempISA(double altitude);             // Temperature in [K]
    static double getPresISA(double altitude);             // Pressure in [hPa]
    static double getWaterVapDensityISA(double altitude);  // Water vapor density in [g/m3]

private:
    size_t findLayerIndex(double altitude_m) const;
    double geometricHeight(double altitude_m) const;
    double calcTempISA(double altitude_m) const;
    double calcPresISA(double altitude_m) const;
    double calcWaterVapDensityISA(double altitude) const;

public:

private:
    // ITU-R P.835-7 constants ("gas constant" * "molar mass of air" / "gravity")
    // -> 9.80665[m/s2] * 28.9645[g/mol] / 8.31446[J/(mol*K)] = 34.1627[g*K/(m*s2)]
    static constexpr double itu_press_const = 34.1632; // [K/km]

    // Atmosphere layer structure
    struct AtmosphereLayer {
        double h;        // Altitude Hi (km)
        double dT_dh;    // Temperature gradient Li (K/km)
    };

    // Constants for the mean annual global reference atmosphere (ITU-R P.835-2, Table 1)
    static constexpr size_t NUM_LAYERS = 8;

    // Atmosphere layers data according to ITU-R P.835-2 (Table 1)
    static constexpr AtmosphereLayer ATMOSPHERE_DATA[NUM_LAYERS] = {
        {  0.0e3,   -6.5},  // [m, K/km] 0  - 11  km
        { 11.0e3,    0.0},  // [m, K/km] 11 - 20  km
        { 20.0e3,    1.0},  // [m, K/km] 20 - 32  km
        { 32.0e3,    2.8},  // [m, K/km] 32 - 47  km
        { 47.0e3,    0.0},  // [m, K/km] 47 - 51  km
        { 51.0e3,   -2.8},  // [m, K/km] 51 - 71  km
        { 71.0e3,   -2.0},  // [m, K/km] 71 - 85  km
        { 84.852e3,  0.0}   // [m, K/km] Above 85 km (gradient not used beyond this assume const temp)
    };

    // Ground-level standard conditions (ITU-R P.835-2, equation 5)
    static constexpr double T0   = 288.15;   // [K]    Standard temperature at sea level         (ITU-R P.835-2 eq 5)
    static constexpr double P0   = 1013.25;  // [hPa]  Standard pressure at sea level            (ITU-R P.835-2 eq 5)
    static constexpr double rho0 = 7.5;      // [g/m³] Standard water vapor density at sea level (ITU-R P.835-2 eq 7)

    // Scale heights for exponential profiles
    static constexpr double h0_water = 2.0;    // [km] Water vapor scale height (ITU-R P.835-7 eq 6)
//    static constexpr double h0_dry   = 6.0;  // [km] Dry atmosphere scale height (ITU-R P.835-2 eq 9)

    static constexpr double R_EARTH_ITU = 6356.766; // [km] Earth's radius for ITU atmosphere calculations

    ItuAtmosphere(const ItuAtmosphere&)            = delete;
    ItuAtmosphere& operator=(const ItuAtmosphere&) = delete;

    // Singleton instance
    static const ItuAtmosphere& instance();
};
#endif /* ITU_ATMOSPHERE_H */
