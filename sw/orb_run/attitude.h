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
    Vec3 P_sat;      /* satellittens position i ECEF [m] */
    Vec3 nadir_ecef; /* enhedsvektor lige ned under satellitten */
};

/* (bredde, længde, højde over WGS84-ellipsoiden) -> ECEF-position [m] */
Vec3 latlon_to_ecef(double lat_deg, double lon_deg, double height_m = 0.0);

/* Lodret op (ellipsoidens normal) ved (bredde, længde), som enhedsvektor i ECEF.
 * Nadir = minus denne. Det er samme definition af nadir som i simulatoren. */
Vec3 local_up_ecef(double lat_deg, double lon_deg);

/* Opsætning for en satellit med fodpunkt (lat, lon) og højden alt_m over ellipsoiden */
AttitudeSetup attitude_setup(double lat_deg, double lon_deg, double alt_m);

/* Opsætning ud fra config.h (SAT_POS_LA/LO, SAT_ALTITUDE_M) */
AttitudeSetup attitude_setup_from_config(void);

/* Bind det hele sammen: fundne landmarks -> vektorpar -> RANSAC/TRIAD -> nadir-vinkel.
 * A_hat er rotationen kamera -> ECEF. Returnerer false (og skriver hvorfor), hvis der
 * ikke kan beregnes en attitude. */
bool estimate_attitude(const std::vector<Landmark> &landmarks, const AttitudeSetup &setup,
                       Mat3 &A_hat, double &nadir_deg);
