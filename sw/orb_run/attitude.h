/* attitude.h - trin 5: attitude-bestemmelse (TRIAD + RANSAC)
 * Fra attitude_determination.cpp, afsnit 1-5. Dens afsnit 6 (FPGA-flag på 0x43C00000 og
 * read_results_from_fpga) er IKKE med: run_rbrief venter allerede på DMA'en, og
 * read_results/find_landmarks giver punkterne. */
#pragma once

#include <vector>
#include "vec3.h"
#include "landmarks.h"

struct CameraParams
{
    double pixel_pitch_mm;  /* p [mm] */
    double focal_length_mm; /* f [mm] */
    int width_px;
    int height_px;
};

/* Alt hvad attitude-beregningen skal vide om kamera og satellit for ét billede */
struct AttitudeSetup
{
    CameraParams cam;
    Vec3 P_sat; /* satellittens position i ECEF [m]. Nadir = -P_sat / |P_sat| */
};

/* (bredde, længde, højde over kuglen) -> ECEF-position [m], kugle med radius EARTH_RADIUS_M:
 *   X = (R+h) cos(phi) cos(lambda),  Y = (R+h) cos(phi) sin(lambda),  Z = (R+h) sin(phi) */
Vec3 latlon_to_ecef(double lat_deg, double lon_deg, double height_m = 0.0);

/* Nadir-vektoren n = -P_sat / |P_sat| (mod Jordens centrum) */
Vec3 nadir_from_position(const Vec3 &P_sat);

/* Opsætning for en satellit med fodpunkt (lat, lon) og højden alt_m over kuglen */
AttitudeSetup attitude_setup(double lat_deg, double lon_deg, double alt_m);

/* Opsætning ud fra config.h (SAT_POS_LA/LO, SAT_ALTITUDE_M) */
AttitudeSetup attitude_setup_from_config(void);

/* Bind det hele sammen: fundne landmarks -> vektorpar -> RANSAC/TRIAD -> nadir-vinkel.
 * A_hat er rotationen kamera -> ECEF. Returnerer false (og skriver hvorfor), hvis der
 * ikke kan beregnes en attitude. */
bool estimate_attitude(const std::vector<Landmark> &landmarks, const AttitudeSetup &setup,
                       Mat3 &A_hat, double &nadir_deg);
