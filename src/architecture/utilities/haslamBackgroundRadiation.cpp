#include "architecture/utilities/haslamBackgroundRadiation.h"
#include <algorithm>
#include <cstring>

// Constructor - private for singleton
HaslamMap::HaslamMap()
    : mapWidth(0), mapHeight(0), initialized(false) {
    // Call initialize() to load the map
}

// Get singleton instance
HaslamMap& HaslamMap::getInstance() {
    static HaslamMap instance;
    return instance;
}

// Initialization function
bool HaslamMap::initialize() { // TODO load with constant path // supportData/BrightnessTemperature/haslam408_dsds_Remazeilles2014.fits
    if (initialized) {
        bskLogger.bskLog(BSK_WARNING, "Sky brithness map already loaded.");
        return true;
    }
    if (loadHaslamMap()) {
        initialized = true;
        return true;
    }
    return false;
}

// Load Haslam map from FITS file
bool HaslamMap::loadHaslamMap() {
    fitsfile* fptr   = nullptr;  // pointer to FITS file
    int       status = 0;        // FITS status

    // Open FITS file
    if (fits_open_file(&fptr, this->filepath.c_str(), READONLY, &status)) {
        char err_text[100];
        fits_get_errstatus(status, err_text);
        bskLogger.bskLog(BSK_ERROR, "Error opening FITS file in HaslamMap");
        return false;
    }
    // Move to the primary HDU (in case there are multiple HDUs)
    int hdutype;
    if (fits_movabs_hdu(fptr, 1, &hdutype, &status)) {
        bskLogger.bskLog(BSK_ERROR, "Error moving to primary HDU in HaslamMap");
        fits_close_file(fptr, &status);
        return false;
    }
    // Read image dimensions
    int naxis;
    long naxes[3] = {1, 1, 1};
    if (fits_get_img_dim(fptr, &naxis, &status)) {
        bskLogger.bskLog(BSK_ERROR, "Error reading image dimensions from FITS file in HaslamMap");
        fits_close_file(fptr, &status);
        return false;
    }
    if (naxis < 2) {
        bskLogger.bskLog(BSK_ERROR, "FITS file must have at least 2 dimensions in HaslamMap");
        fits_close_file(fptr, &status);
        return false;
    }
    if (fits_get_img_size(fptr, std::min(naxis, 3), naxes, &status)) {
        bskLogger.bskLog(BSK_ERROR, "Error reading image dimensions from FITS file in HaslamMap");
        fits_close_file(fptr, &status);
        return false;
    }
    this->mapWidth  = naxes[0];
    this->mapHeight = naxes[1];
    long npixels = this->mapWidth * this->mapHeight;

    // Resize vector to hold all pixels
    brightnessTemperatures.resize(npixels);

    // Read image data as doubles
    long fpixel[3] = {1, 1, 1};  // First pixel to read (FITS uses 1-based indexing)
    if (fits_read_pix(fptr, TDOUBLE, fpixel, npixels, nullptr,
                      brightnessTemperatures.data(), nullptr, &status)) {
        char err_text[100];
        fits_get_errstatus(status, err_text);
        std::cerr << "Error reading image data from FITS file: " << err_text << std::endl;
        brightnessTemperatures.clear();
        fits_close_file(fptr, &status);
        return false;
    }
    // Close FITS file
    fits_close_file(fptr, &status);

    return true;
}

// Convert spherical coordinates to pixel indices
void HaslamMap::sphericalToPixel(double theta, double phi, int& pixX, int& pixY) const {
    // Normalize phi to [0, 2*pi]
    while (phi < 0) phi += 2.0 * MPI;
    while (phi > 2.0 * MPI) phi -= 2.0 * MPI;

    // Clamp theta to [0, pi]
    theta = std::max(0.0, std::min(MPI, theta));

    // Convert to galactic coordinates (assuming the map is in galactic coordinates)
    // For standard cylindrical projection (CAR - Plate Carrée):
    // longitude maps linearly to X: [0, 2*pi] -> [0, mapWidth-1]
    // latitude maps linearly to Y: [-pi/2, pi/2] -> [0, mapHeight-1]

    // Convert from spherical (theta, phi) to (lat, lon)
    // theta is colatitude (0 at north pole, pi at south pole)
    // phi is azimuth (0 to 2*pi)
    double lat = MPI/2.0 - theta;  // Convert to latitude [-pi/2, pi/2]
    double lon = phi;                // Longitude [0, 2*pi]

    // For Mollweide or other projections, this would be different
    // Assuming simple cylindrical projection for now
    double x = lon / (2.0 * MPI) * (mapWidth - 1);
    double y = (lat + MPI/2.0) / MPI * (mapHeight - 1);

    // Flip Y if needed (depends on FITS convention)
    y = mapHeight - 1 - y;

    pixX = static_cast<int>(x);
    pixY = static_cast<int>(y);

    // Clamp to valid range
    pixX = std::max(0, std::min(static_cast<int>(mapWidth - 1), pixX));
    pixY = std::max(0, std::min(static_cast<int>(mapHeight - 1), pixY));
}

// Bilinear interpolation for smooth brightness temperature
double HaslamMap::bilinearInterpolation(double x, double y) const {
    // Get integer pixel coordinates
    int x0 = static_cast<int>(std::floor(x));
    int y0 = static_cast<int>(std::floor(y));
    int x1 = x0 + 1;
    int y1 = y0 + 1;

    // Clamp to valid range
    x0 = std::max(0, std::min(static_cast<int>(mapWidth - 1), x0));
    x1 = std::max(0, std::min(static_cast<int>(mapWidth - 1), x1));
    y0 = std::max(0, std::min(static_cast<int>(mapHeight - 1), y0));
    y1 = std::max(0, std::min(static_cast<int>(mapHeight - 1), y1));

    // Get fractional parts
    double fx = x - x0;
    double fy = y - y0;

    // Get pixel values
    double v00 = brightnessTemperatures[y0 * mapWidth + x0];
    double v01 = brightnessTemperatures[y0 * mapWidth + x1];
    double v10 = brightnessTemperatures[y1 * mapWidth + x0];
    double v11 = brightnessTemperatures[y1 * mapWidth + x1];

    // Bilinear interpolation
    double v0 = v00 * (1 - fx) + v01 * fx;
    double v1 = v10 * (1 - fx) + v11 * fx;
    return v0 * (1 - fy) + v1 * fy;
}

// Get brightness temperature at given celestial coordinates
double HaslamMap::getBrightnessTemperature(Eigen::MRPd sigma_NA, std::vector<double> HPBW) const {
    if (!initialized) {
//        bskLogger.bskLog(BSK_ERROR, "Haslam map not initialized. Call initialize first.");
        return 0.0;
    }

    //----------------------------------------------------------------------
    // 1. Convert MRP to DCM and obtain pointing vector in inertial frame
    //----------------------------------------------------------------------
    Eigen::Matrix3d dcm_AN = sigma_NA.toRotationMatrix();
    Eigen::Vector3d boresight_N = dcm_AN * Eigen::Vector3d(1, 0, 0); // antenna boresight
    boresight_N.normalize();

    //----------------------------------------------------------------------
    // 2. Convert inertial → Galactic
    //----------------------------------------------------------------------

    Eigen::Vector3d boresight_G = dcm_GN * boresight_N;
    boresight_G.normalize();

    //----------------------------------------------------------------------
    // 3. Convert to spherical (Galactic lon=phi, lat=pi/2-theta)
    //----------------------------------------------------------------------
    double theta0 = std::acos(boresight_G.z());
    double phi0   = std::atan2(boresight_G.y(), boresight_G.x());
    if (phi0 < 0) phi0 += 2.0 * MPI;

    //----------------------------------------------------------------------
    // 4. Beam-weighted average sampling
    //----------------------------------------------------------------------
    double hpbw_az = HPBW[0] * M_PI / 180.0;
    double hpbw_el = HPBW[1] * M_PI / 180.0;

    double sigma_az = hpbw_az / std::sqrt(8.0 * std::log(2.0));
    double sigma_el = hpbw_el / std::sqrt(8.0 * std::log(2.0));

    double dDeg = 0.5 * M_PI/180.0; // 0.5 deg in radians
    double sumW = 0.0;
    double sumT = 0.0;

    for(double dAz = -3*hpbw_az; dAz <= 3*hpbw_az; dAz += dDeg){
        for(double dEl = -3*hpbw_el; dEl <= 3*hpbw_el; dEl += dDeg){

            double w = std::exp(-0.5*(dAz*dAz/(sigma_az*sigma_az)
                                    + dEl*dEl/(sigma_el*sigma_el)));

            double theta = theta0 + dEl;
            double phi   = phi0 + dAz;

            int px, py;
            sphericalToPixel(theta, phi, px, py);

            // continuous coordinates for interpolation
            double Tb = bilinearInterpolation(px, py);

            sumT += w * Tb;
            sumW += w;
        }
    }

    if (sumW <= 0) return 0.0;
    return sumT / sumW;  // brightness temperature, K
}
