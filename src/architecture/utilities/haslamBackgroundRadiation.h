#ifndef HASLAM_BACKGROUND_RADIATION_H
#define HASLAM_BACKGROUND_RADIATION_H

#include <iostream>
#include <vector>
#include "fitsio.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/avsEigenSupport.h"
#include "architecture/utilities/bskLogging.h"

/**
 * @brief Singleton class for Haslam 408 MHz all-sky background radiation map
 *
 * This class reads the Haslam 408 MHz all-sky map from a FITS file and provides
 * brightness temperature lookups for given celestial coordinates.
 *
 */

// J2000/ICRS to Galactic (constructed from IAU 1958 / Derek Jones 1987)
static const Eigen::Matrix3d dcm_GN = [](){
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

    double getBrightnessTemperature(Eigen::MRPd r_NA_, std::vector<double> HPBW) const;

    bool isInitialized() const { return initialized; }

    void getMapDimensions(long& width, long& height) const {
        width  = mapWidth;
        height = mapHeight;
    }

    BSKLogger      bskLogger;             //!< BSK Logging

    // Delete copy constructor and assignment operator for singleton
    HaslamMap(const HaslamMap&) = delete;
    HaslamMap& operator=(const HaslamMap&) = delete;

private:
    HaslamMap();
    ~HaslamMap() = default;

    bool loadHaslamMap();

    void sphericalToPixel(double theta, double phi, int& pixX, int& pixY) const;

    double bilinearInterpolation(double x, double y) const;

    // Member variables
    std::vector<double> brightnessTemperatures;                                                            ///< Brightness temperature data
    long mapWidth;                                                                                         ///< Map width in pixels
    long mapHeight;                                                                                        ///< Map height in pixels
    bool initialized;                                                                                      ///< Flag indicating if map is loaded
    const std::string filepath = "supportData/BrightnessTemperature/haslam408_dsds_Remazeilles2014.fits";  ///< Path to loaded FITS file
};

#endif // HASLAM_BACKGROUND_RADIATION_H
