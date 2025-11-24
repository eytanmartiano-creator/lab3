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

#include "architecture/utilities/haslamBackgroundRadiation.h"
#include <algorithm>
#include <cstring>

// Constructor - private for singleton
HaslamMap::HaslamMap()
    : nside(0), npix(0), initialized(false), beamSize_arcmin(56.0) {
}

// Get singleton instance
HaslamMap& HaslamMap::getInstance() {
    static HaslamMap instance;
    return instance;
}

// Initialization function
bool HaslamMap::initialize() {
    if (initialized) {
        bskLogger.bskLog(BSK_WARNING, "Sky brightness map already loaded.");
        return true;
    }
    if (loadHaslamMap()) {
        initialized = true;
        return true;
    }
    return false;
}

// Load Haslam map from HEALPix FITS file
bool HaslamMap::loadHaslamMap() {
    fitsfile* fptr   = nullptr;
    int       status = 0;

    // Open FITS file
    if (fits_open_file(&fptr, this->filepath.c_str(), READONLY, &status)) {
        char err_text[256];
        fits_get_errstatus(status, err_text);
        std::string errMsg = "Error opening FITS file '" + filepath + "': " + std::string(err_text);
        bskLogger.bskLog(BSK_ERROR, errMsg.c_str());
        return false;
    }

    // Move to the binary table extension (HDU 2)
    int hdutype;
    if (fits_movabs_hdu(fptr, 2, &hdutype, &status)) {
        bskLogger.bskLog(BSK_ERROR, "Error moving to binary table HDU in HaslamMap");
        fits_close_file(fptr, &status);
        return false;
    }

    // Verify it's a binary table
    if (hdutype != BINARY_TBL) {
        bskLogger.bskLog(BSK_ERROR, "HDU 2 is not a binary table in HaslamMap");
        fits_close_file(fptr, &status);
        return false;
    }

    // Read HEALPix parameters from header
    long nside_header;
    char ordering[20], pixtype[20];

    // Read NSIDE
    if (fits_read_key(fptr, TLONG, "NSIDE", &nside_header, nullptr, &status)) {
        bskLogger.bskLog(BSK_ERROR, "Error reading NSIDE from FITS header");
        fits_close_file(fptr, &status);
        return false;
    }
    this->nside = nside_header;
    this->npix = 12 * nside * nside;  // Total pixels in HEALPix

    // Read and verify PIXTYPE
    fits_read_key(fptr, TSTRING, "PIXTYPE", pixtype, nullptr, &status);
    if (status || strcmp(pixtype, "HEALPIX") != 0) {
        bskLogger.bskLog(BSK_ERROR, "FITS file is not in HEALPix format");
        fits_close_file(fptr, &status);
        return false;
    }

    // Read and verify ORDERING
    fits_read_key(fptr, TSTRING, "ORDERING", ordering, nullptr, &status);
    if (status || strcmp(ordering, "RING") != 0) {
        bskLogger.bskLog(BSK_ERROR, "HEALPix map must be in RING ordering");
        fits_close_file(fptr, &status);
        return false;
    }

    // Read beam size
    fits_read_key(fptr, TDOUBLE, "BEAMSIZE", &beamSize_arcmin, nullptr, &status);
    status = 0;  // Reset status as BEAMSIZE might not exist

    // Get number of rows and columns
    long nrows;
    int ncols;
    fits_get_num_rows(fptr, &nrows, &status);
    fits_get_num_cols(fptr, &ncols, &status);

    if (status) {
        bskLogger.bskLog(BSK_ERROR, "Error reading table dimensions");
        fits_close_file(fptr, &status);
        return false;
    }

    // Calculate total number of temperature values
    // Each row contains 1024 float values (TFORM1 = '1024E')
    long values_per_row = 1024;
    long total_values = nrows * values_per_row;

    if (total_values != npix) {
        std::string errMsg = "Mismatch: expected " + std::to_string(npix) +
                           " pixels but got " + std::to_string(total_values);
        bskLogger.bskLog(BSK_ERROR, errMsg.c_str());
        fits_close_file(fptr, &status);
        return false;
    }

    // Resize vector to hold all pixels
    brightnessTemperatures.resize(npix);

    // Read the temperature data from the binary table
    // Column 1 contains the temperature data
    int colnum = 1;  // Temperature column
    LONGLONG firstrow = 1;  // FITS uses 1-based indexing
    LONGLONG firstelem = 1;
    LONGLONG nelements = npix;
    float nullval = 0.0;
    int anynull;

    // Read all temperature data
    if (fits_read_col(fptr, TFLOAT, colnum, firstrow, firstelem, nelements,
                      &nullval, brightnessTemperatures.data(), &anynull, &status)) {
        char err_text[256];
        fits_get_errstatus(status, err_text);
        std::string errMsg = "Error reading temperature data: " + std::string(err_text);
        bskLogger.bskLog(BSK_ERROR, errMsg.c_str());
        brightnessTemperatures.clear();
        fits_close_file(fptr, &status);
        return false;
    }

    // Close FITS file
    fits_close_file(fptr, &status);

    bskLogger.bskLog(BSK_INFORMATION,
        ("Loaded Haslam map: NSIDE=" + std::to_string(nside) +
         ", NPIX=" + std::to_string(npix) +
         ", BeamSize=" + std::to_string(beamSize_arcmin) + " arcmin").c_str());

    return true;
}

// Convert spherical coordinates (theta, phi) to HEALPix pixel index (RING scheme)
long HaslamMap::ang2pix_ring(double theta, double phi) const {
    // Ensure phi is in [0, 2*pi]
    while (phi < 0) phi += 2.0 * M_PI;
    while (phi >= 2.0 * M_PI) phi -= 2.0 * M_PI;

    // Ensure theta is in [0, pi]
    theta = std::max(0.0, std::min(M_PI, theta));

    double z = std::cos(theta);
    double za = std::abs(z);
    double tt = phi / (0.5 * M_PI);  // in [0, 4]

    long nl2 = 2 * nside;
    long nl4 = 4 * nside;
    long ncap = nl2 * (nside - 1);  // pixels in north polar cap
    long npix_total = 12 * nside * nside;

    long jp, jm, ipix;

    if (za <= 2.0/3.0) {
        // Equatorial region
        jp = long(nside * (0.5 + tt - z * 0.75));
        jm = long(nside * (0.5 + tt + z * 0.75));

        long ir = nside + 1 + jp - jm;  // ring number (1 to 4*nside-1)
        long kshift = 0;
        if (ir % 2 == 0) kshift = 1;

        long ip = long((jp + jm - nside + kshift + 1) / 2) + 1;
        if (ip > nl4) ip -= nl4;

        ipix = ncap + nl4 * (ir - nside) + ip - 1;
    } else {
        // Polar caps
        double tp = tt - std::floor(tt);
        double tmp = std::sqrt(3.0 * (1.0 - za));

        jp = long(nside * tp * tmp);
        jm = long(nside * (1.0 - tp) * tmp);
        jp = std::min(nside - 1, jp);
        jm = std::min(nside - 1, jm);

        long ir = jp + jm + 1;
        long ip = long(tt * ir) + 1;
        if (ip > 4 * ir) ip -= 4 * ir;

        if (z > 0) {
            // North polar cap
            ipix = 2 * ir * (ir - 1) + ip - 1;
        } else {
            // South polar cap
            ipix = npix_total - 2 * ir * (ir + 1) + ip - 1;
        }
    }

    return ipix;
}

// Convert HEALPix pixel index to spherical coordinates (RING scheme)
void HaslamMap::pix2ang_ring(long ipix, double& theta, double& phi) const {
    long nl2 = 2 * nside;
    long nl4 = 4 * nside;
    long ncap = nl2 * (nside - 1);
    long npix_total = 12 * nside * nside;

    if (ipix < ncap) {
        // North polar cap
        long iring = long(0.5 * (1 + std::sqrt(1 + 2 * ipix)));
        long iphi = ipix + 1 - 2 * iring * (iring - 1);

        theta = std::acos(1.0 - iring * iring / (3.0 * nside * nside));
        phi = (iphi - 0.5) * M_PI / (2.0 * iring);
    } else if (ipix < npix_total - ncap) {
        // Equatorial region
        long ip = ipix - ncap;
        long iring = ip / nl4 + nside;
        long iphi = ip % nl4 + 1;

        double fodd = ((iring + nside) % 2) ? 1.0 : 0.5;

        theta = std::acos((nl2 - iring) / (1.5 * nside));
        phi = (iphi - fodd) * M_PI / nl2;
    } else {
        // South polar cap
        long ip = npix_total - ipix;
        long iring = long(0.5 * (1 + std::sqrt(2 * ip - 1)));
        long iphi = 4 * iring + 1 - (ip - 2 * iring * (iring - 1));

        theta = std::acos(-1.0 + iring * iring / (3.0 * nside * nside));
        phi = (iphi - 0.5) * M_PI / (2.0 * iring);
    }
}

// Query pixels within a disc around a given direction
std::vector<long> HaslamMap::query_disc(double theta0, double phi0, double radius) const {
    std::vector<long> pixels;

    // Convert center to unit vector
    double st0 = std::sin(theta0);
    double ct0 = std::cos(theta0);
    double sp0 = std::sin(phi0);
    double cp0 = std::cos(phi0);
    Eigen::Vector3d v0(st0 * cp0, st0 * sp0, ct0);

    // Compute cos(radius) for comparison
    double cosrad = std::cos(radius);

    // Simple implementation: check all pixels (inefficient but correct)
    // For production, use HEALPix's optimized query_disc algorithm
    for (long ipix = 0; ipix < npix; ++ipix) {
        double theta, phi;
        pix2ang_ring(ipix, theta, phi);

        double st = std::sin(theta);
        double ct = std::cos(theta);
        double sp = std::sin(phi);
        double cp = std::cos(phi);
        Eigen::Vector3d v(st * cp, st * sp, ct);

        if (v.dot(v0) >= cosrad) {
            pixels.push_back(ipix);
        }
    }

    return pixels;
}

// Get temperature at a specific pixel
double HaslamMap::getPixelTemperature(long ipix) const {
    if (ipix < 0 || ipix >= npix) return 0.0;
    return brightnessTemperatures[ipix];
}

// Scale brightness temperature from 408 MHz to another frequency
double HaslamMap::scaleToFrequency(double T_408, double targetFreq_Hz) const {
    // Spectral index for Galactic synchrotron radiation
    const double beta = -2.7;  // Typical value, could be made configurable
    const double f_408 = 408e6;  // 408 MHz in Hz

    return T_408 * std::pow(targetFreq_Hz / f_408, beta);
}

// Get brightness temperature at given celestial coordinates with beam averaging
double HaslamMap::getBrightnessTemperature(Eigen::MRPd sigma_AN, std::vector<double> HPBW) const {
    if (!initialized) {
        return 0.0;
    }

    // 1. Get antenna boresight in inertial frame
    Eigen::Matrix3d dcm_AN = sigma_AN.toRotationMatrix();
    Eigen::Vector3d boresight_N = dcm_AN.col(0);  // First column is x-axis in antenna frame
    boresight_N.normalize();

    // 2. Transform to Galactic coordinates
    Eigen::Vector3d boresight_G = dcm_GN * boresight_N;
    boresight_G.normalize();

    // 3. Convert to spherical Galactic coordinates
    double theta0 = std::acos(boresight_G.z());  // Colatitude
    double phi0 = std::atan2(boresight_G.y(), boresight_G.x());
    if (phi0 < 0) phi0 += 2.0 * M_PI;

    // 4. Get beam parameters
    double hpbw_az = HPBW[0];  // Already in radians
    double hpbw_el = HPBW[1];

    // Convert to Gaussian sigma
    double sigma_az = hpbw_az / (2.0 * std::sqrt(2.0 * std::log(2.0)));
    double sigma_el = hpbw_el / (2.0 * std::sqrt(2.0 * std::log(2.0)));

    // 5. Query disc of pixels within beam
    double search_radius = 3.0 * std::max(sigma_az, sigma_el);  // 3-sigma radius
    std::vector<long> pixels = query_disc(theta0, phi0, search_radius);

    // 6. If no pixels found (shouldn't happen), just use center pixel
    if (pixels.empty()) {
        long center_pix = ang2pix_ring(theta0, phi0);
        return getPixelTemperature(center_pix);
    }

    // 7. Compute beam-weighted average
    double sumW = 0.0;
    double sumT = 0.0;

    for (long ipix : pixels) {
        // Get pixel direction
        double theta, phi;
        pix2ang_ring(ipix, theta, phi);

        // Compute angular separation components
        // This is approximate but sufficient for small angles
        double dAz = (phi - phi0) * std::sin(theta0);
        double dEl = theta - theta0;

        // Handle wraparound for azimuth
        if (dAz > M_PI) dAz -= 2.0 * M_PI;
        if (dAz < -M_PI) dAz += 2.0 * M_PI;

        // Gaussian beam weight
        double w = std::exp(-0.5 * (dAz*dAz/(sigma_az*sigma_az) +
                                    dEl*dEl/(sigma_el*sigma_el)));

        // Only include pixels with significant weight
        if (w > 0.01) {
            double T = getPixelTemperature(ipix);
            sumT += w * T;
            sumW += w;
        }
    }

    if (sumW <= 0) return 0.0;
    return sumT / sumW;
}
