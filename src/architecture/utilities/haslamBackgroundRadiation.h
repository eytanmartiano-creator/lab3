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

#ifndef HASLAM_BACKGROUND_RADIATION_H
#define HASLAM_BACKGROUND_RADIATION_H

#include <iostream>
#include <vector>
#include <cmath>
#include "fitsio.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/bskLogging.h"

// HEALPix constants
constexpr long NS_MAX = 8192;  // Maximum NSIDE

/**
 * @brief Singleton class for Haslam 408 MHz all-sky background radiation map
 *
 * This class reads the Haslam 408 MHz all-sky map from a FITS file and provides
 * brightness temperature lookups for given celestial coordinates.
 *
 */

// J2000/ICRS to Galactic (constructed from IAU 1958 / Derek Jones 1987)
static const Eigen::Matrix3d dcm_GN = [](){ // TODO move this to astroConstants file
    Eigen::Matrix3d R;
    R <<
        -0.0548755604, -0.8734370902, -0.4838350155,
         0.4941094279, -0.4448296300,  0.7469822445,
        -0.8676661490, -0.1980763734,  0.4559837762;
    return R;
}();

class HaslamMap {
public:
    static HaslamMap& getInstance();

    bool initialize();

    double getBrightnessTemperature(Eigen::MRPd sigma_AN, std::vector<double> HPBW) const;

    // Scale brightness temperature from 408 MHz to another frequency
    double scaleToFrequency(double T_408, double targetFreq_Hz) const;

    bool isInitialized() const { return initialized; }

// Get map parameters
    long getNside() const { return nside; }
    long getNpix() const { return npix; }

    BSKLogger      bskLogger;             //!< BSK Logging

    // Delete copy constructor and assignment operator for singleton
    HaslamMap(const HaslamMap&)            = delete;
    HaslamMap& operator=(const HaslamMap&) = delete;

private:
    HaslamMap();
    ~HaslamMap() = default;

    bool loadHaslamMap();

    // HEALPix utility functions
    long ang2pix_ring(double theta, double phi) const;
    void pix2ang_ring(long ipix, double& theta, double& phi) const;
    std::vector<long> query_disc(double theta0, double phi0, double radius) const;

    // Get temperature at a specific HEALPix pixel
    double getPixelTemperature(long ipix) const;

    // Member variables
    std::vector<float> brightnessTemperatures;  ///< Brightness temperature data
    long nside;                                  ///< HEALPix NSIDE parameter
    long npix;                                   ///< Total number of pixels
    bool initialized;                            ///< Flag indicating if map is loaded
    double beamSize_arcmin;                      ///< Original beam size in arcminutes
    const std::string filepath = "supportData/BrightnessTemperature/haslam408_dsds_Remazeilles2014.fits";
};

#endif // HASLAM_BACKGROUND_RADIATION_H
