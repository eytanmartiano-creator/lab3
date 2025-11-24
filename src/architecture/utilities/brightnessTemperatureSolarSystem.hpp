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

# ifndef BRIGHTNESS_TEMPERATURE_SOLAR_SYSTEM_H
# define BRIGHTNESS_TEMPERATURE_SOLAR_SYSTEM_H

#include <string>
double getBrightnessTemperatureFromData(const std::string& celestialBody, double frequency_Hz) {
    double T_0 = 290.0; // [K] Reference temperature in (ITU-R P.372-17)
    // Placeholder function - in practice, this would read from data files or use empirical models
    if (celestialBody == "Sun") {
        // Sun brightness temperature modeled after ITU-R P.372-17 Figure 10
        if (frequency_Hz >= 1e8 && frequency_Hz < 1e9) { // Frequency between 100 MHz and 1 GHz
            return 1e8; // [K] (ITU-R P.372-17, Figure 10 "Quiet Sun")
        } else if (frequency_Hz < 1.4e9 && frequency_Hz > 1e9) { // Frequency between 1 GHz and 1.4 GHz
            return pow(10, 5.4525) * pow((frequency_Hz * 1e-9), -1.6044); // [K] (ITU-R P.372-17, Figure 10 "Quiet Sun")
        } else if (frequency_Hz >= 1.4e9 && frequency_Hz < 1e10) { // Between 1.4 GHz and 10 GHz
            return pow(10, 4.8891) * pow((frequency_Hz * 1e-9), -0.78897); // [K] (ITU-R P.372-17, Figure 10 "Quiet Sun")
        } else if (frequency_Hz >= 1e10 && frequency_Hz < 1e11) { // Between 10 GHz and 100 GHz
            return pow(10, 4.1985) * pow((frequency_Hz * 1e-9), -0.14); // [K] [K] (ITU-R P.372-17, Figure 10 "Quiet Sun")
        } else {
            return CMB_TEMPERATURE; // [K] TODO
        }
    } else if (celestialBody == "Earth") {
        // Example: Simple model for Earth brightness temperature
        return 300.0; // [K] worst case value
    } else if (celestialBody == "Moon") {
        if (frequency_Hz >= 1e9) { // Above 1 GHz
            return 280.0; // [K] (ITU-R P.372-17, Section 6 "worst case, full moon")
        } else {
            return 0.0;   // [K] Below 1 GHz moon is neglected
        }
        // Example: Simple model for Moon brightness temperature
        return 220.0; // [K]
    } else if (celestialBody == "Galaxy") {
        if (frequency_Hz <= 1.16e9 && frequency_Hz > 1e8) {                   // Below 1.16 GHz and above 100 MHz
            return pow(10, 0.99125) * pow((frequency_Hz * 1e-9), -2.94474);   // [K] (ITU-R P.372-17, Figure 10)
            //return 4e3 * pow((frequency_Hz * 1e-9/0.2), -CMB_TEMPERATURE);    // [K] (ITU-R P.372 legacy equation (higher Noise temperatures))
        } else if (frequency_Hz <= 1e8) {                                     // Below 100 MHz
            double F_am_dB = 52.0 - 23.0 * log(frequency_Hz * 1e-9);              // [dB] (ITU-R P.372-17, eq: 14)
            return (pow(10, (F_am_dB/10)) - 1) * T_0;                         // [K] Convert Noise Power to Noise Temperature (10^(F_am_dB/10)−1)×290 K
//            return pow(10, 2.69897) * pow((frequency_Hz * 1e-9), -2.55); // TODO find source for this
            //Tb(fi) = Tb (f0) ( fi /f0)– 2.75 + 2.75 // [K] (ITU-R P.372-17, eq: 15)
        } else if (frequency_Hz > 1.16e9) {          // Above 1.16 GHz and below 100 GHz
            return CMB_TEMPERATURE; // [K] (ITU-R P.372-17, Figure 10)
        }
        // Example: Simple model for Galactic background brightness temperature
        return 5.0 * pow((frequency_Hz / 1e9), -2.7); // K, scaled with frequency
    } else {
        return 0.0; // Unknown body
    }
}

#endif // BRIGHTNESS_TEMPERATURE_SOLAR_SYSTEM_H
