/* attitude.cpp - koordinat-omregning, TRIAD, RANSAC og nadir-vinkel */
#include "attitude.h"
#include "config.h"
#include "templates.h"

#include <limits>
#include <stdio.h>

/* Ét landmark set fra to sider: fra kameraet og fra satellitten */
struct VectorPair
{
    int id;     /* landmark-id (så RANSAC ikke parrer en landmark med sig selv) */
    double x;   /* landmarkets punkt på sensoren [pixel] */
    double y;
    Vec3 P;     /* landmarkets position i ECEF, P_i [m] */
    Vec3 C_hat; /* C_i = B_i / |B_i|: enhedsvektor i kameraets koordinater */
    Vec3 W_hat; /* W_i = R_i / |R_i|: enhedsvektor i ECEF, R_i = P_i - P_sat */
};

/* ======================================================================
 * Koordinat-omregning
 * ====================================================================== */

/* Kugle-tilnærmelse i ECEF (rapporten):
 *   X = R cos(phi) cos(lambda),  Y = R cos(phi) sin(lambda),  Z = R sin(phi)
 * Med højde h over overfladen bruges R + h (bruges til satellitten). */
Vec3 latlon_to_ecef(double lat_deg, double lon_deg, double height_m)
{
    double phi = lat_deg * DEG2RAD;
    double lambda = lon_deg * DEG2RAD;
    double r = EARTH_RADIUS_M + height_m;
    return {r * std::cos(phi) * std::cos(lambda),
            r * std::cos(phi) * std::sin(lambda),
            r * std::sin(phi)};
}

/* n = -P_sat / |P_sat| */
Vec3 nadir_from_position(const Vec3 &P_sat)
{
    return normalize(P_sat) * -1.0;
}

/* Pixel (x, y) -> B = [d_x, d_y, f], med d = (pixel - midten) * p [mm].
 * +x til højre, +y nedad, +z ud langs kameraets akse. (0, 0) er midten af sensoren. */
static Vec3 pixel_to_B(double x_raw, double y_raw, const CameraParams &cam)
{
    double cx = (cam.width_px - 1.0) * 0.5;  /* 2027,5 */
    double cy = (cam.height_px - 1.0) * 0.5; /* 1519,5 */
    double d_x = (x_raw - cx) * cam.pixel_pitch_mm;
    double d_y = (y_raw - cy) * cam.pixel_pitch_mm;
    return Vec3{d_x, d_y, cam.focal_length_mm};
}

/* Byg et vektorpar ud fra punkt på sensoren og landmarkets ECEF-position:
 * C = B / |B|,  W = R / |R|,  R = P - P_sat */
static VectorPair make_pair(int id, double x, double y, const Vec3 &P, const AttitudeSetup &setup)
{
    VectorPair vp;
    vp.id = id;
    vp.x = x;
    vp.y = y;
    vp.P = P;
    vp.C_hat = normalize(pixel_to_B(x, y, setup.cam));
    vp.W_hat = normalize(P - setup.P_sat);
    return vp;
}

/* ======================================================================
 * TRIAD og RANSAC
 * ====================================================================== */

/* TRIAD med to vektorpar -> rotationsmatrix A_hat (kamera -> ECEF)
 *   M_B = (B_1 x B_2) / |B_1 x B_2|,   M_R = (R_1 x R_2) / |R_1 x R_2|
 *   A_hat = [W_1 | M_R | W_1 x M_R] * [C_1 | M_B | C_1 x M_B]^T
 * (C og W er B og R normaliseret, så krydsprodukterne har samme retning) */
static bool compute_triad(const VectorPair &p1, const VectorPair &p2, Mat3 &A_hat)
{
    Vec3 cross_C = cross(p1.C_hat, p2.C_hat);
    Vec3 cross_W = cross(p1.W_hat, p2.W_hat);

    /* Næsten parallelle vektorer: krydsproduktet kan ikke normaliseres sikkert */
    if (norm(cross_C) < 1e-9 || norm(cross_W) < 1e-9)
        return false;

    Vec3 M_B = normalize(cross_C);
    Vec3 M_R = normalize(cross_W);

    Mat3 W_basis = make_basis(p1.W_hat, M_R, cross(p1.W_hat, M_R));
    Mat3 C_basis = make_basis(p1.C_hat, M_B, cross(p1.C_hat, M_B));

    /* A_hat = [W_1 | M_R | W_1 x M_R] * [C_1 | M_B | C_1 x M_B]^T */
    A_hat = mat_mul(W_basis, transpose(C_basis));
    return true;
}

/* RANSAC: prøv alle par (i, j) af forskellige landmarks som gæt på rotationen.
 * Med gættet A forudsiges hvert landmarks punkt på sensoren (x_hat_p = A^T W_p) og
 * vinklen til det fundne punkt (C_p) afgør om det er inlier eller outlier.
 * Returnerer indeks på inliers for det bedste gæt: færrest outliers vinder;
 * ved lighed vinder bedste forudsigelse (mindst samlet vinkelfejl). */
static std::vector<size_t> find_best_inliers(const std::vector<VectorPair> &pairs, double thresh_rad)
{
    const size_t N = pairs.size();
    size_t min_outliers = std::numeric_limits<size_t>::max();
    double best_inlier_error_sum = std::numeric_limits<double>::max();
    std::vector<size_t> best_inliers;

    for (size_t i = 0; i < N; ++i)
    {
        for (size_t j = i + 1; j < N; ++j)
        {
            if (pairs[i].id == pairs[j].id)
                continue;

            Mat3 A_cand{};
            if (!compute_triad(pairs[i], pairs[j], A_cand))
                continue;
            Mat3 A_cand_T = transpose(A_cand); /* ECEF -> kamera */

            std::vector<size_t> current_inliers;
            size_t outliers = 0;
            double inlier_error_sum = 0.0;

            /* Forudsig alle punkter på sensoren og sammenlign med de fundne */
            for (size_t k = 0; k < N; ++k)
            {
                Vec3 C_pred = mat_vec_mul(A_cand_T, pairs[k].W_hat);
                double err_rad = angle_between_rad(C_pred, pairs[k].C_hat);
                if (err_rad <= thresh_rad)
                {
                    current_inliers.push_back(k);
                    inlier_error_sum += err_rad;
                }
                else
                    ++outliers;
            }

            if (outliers < min_outliers ||
                (outliers == min_outliers && inlier_error_sum < best_inlier_error_sum))
            {
                min_outliers = outliers;
                best_inlier_error_sum = inlier_error_sum;
                best_inliers = current_inliers;
            }
        }
    }
    return best_inliers;
}

/* Gennemsnit af pairs[idx[from]] .. pairs[idx[to - 1]] som ét repræsentativt punkt:
 * sensorpunkterne (x, y) og landmark-positionerne P midles, og først derefter laves
 * sigtelinje-vektorerne C og W ud fra gennemsnittet. */
static VectorPair average_pair(const std::vector<VectorPair> &pairs, const std::vector<size_t> &idx,
                               size_t from, size_t to, int id, const AttitudeSetup &setup)
{
    double sum_x = 0.0, sum_y = 0.0;
    Vec3 sum_P{0, 0, 0};
    for (size_t k = from; k < to; ++k)
    {
        sum_x += pairs[idx[k]].x;
        sum_y += pairs[idx[k]].y;
        sum_P = sum_P + pairs[idx[k]].P;
    }
    double n = (double)(to - from);
    return make_pair(id, sum_x / n, sum_y / n, sum_P / n, setup);
}

/* RANSAC + endelig TRIAD på to gennemsnitlige inlier-grupper */
static bool estimate_attitude_ransac(const std::vector<VectorPair> &pairs, const AttitudeSetup &setup,
                                     double inlier_thresh_deg, Mat3 &best_A_final)
{
    if (pairs.size() < 2)
        return false;

    std::vector<size_t> inliers = find_best_inliers(pairs, inlier_thresh_deg * DEG2RAD);
    if (inliers.size() < 2)
        return false;

    /* Sorter inliers efter x-koordinaten på sensoren og del dem i to halvdele,
     * så de to gennemsnitspunkter ligger adskilt og vektorerne ikke er parallelle */
    std::sort(inliers.begin(), inliers.end(),
              [&pairs](size_t a, size_t b) { return pairs[a].x < pairs[b].x; });

    size_t mid = inliers.size() / 2;
    VectorPair group1 = average_pair(pairs, inliers, 0, mid, -1, setup);
    VectorPair group2 = average_pair(pairs, inliers, mid, inliers.size(), -2, setup);
    return compute_triad(group1, group2, best_A_final);
}

/* theta = arccos(v_cam . n), hvor v_cam = A_hat * [0, 0, 1] = 3. søjle i A_hat
 * og n = -P_sat / |P_sat| */
static double compute_nadir_angle_deg(const Mat3 &A_hat, const Vec3 &P_sat)
{
    Vec3 v_cam = normalize(Vec3{A_hat.m[0][2], A_hat.m[1][2], A_hat.m[2][2]});
    return angle_between_rad(v_cam, nadir_from_position(P_sat)) * RAD2DEG;
}

/* ======================================================================
 * Samlet
 * ====================================================================== */

AttitudeSetup attitude_setup(double lat_deg, double lon_deg, double alt_m)
{
    AttitudeSetup s;
    s.cam = CameraParams{UNIT_CELL_SIZE, FOCAL_LENGTH, IMG_WIDTH, IMG_HEIGHT};
    s.P_sat = latlon_to_ecef(lat_deg, lon_deg, alt_m);
    return s;
}

AttitudeSetup attitude_setup_from_config(void)
{
    return attitude_setup(SAT_POS_LA, SAT_POS_LO, SAT_ALTITUDE_M);
}

/* Ét vektorpar pr. landmark med kendte koordinater */
static std::vector<VectorPair> make_vector_pairs(const std::vector<Landmark> &landmarks,
                                                 const AttitudeSetup &setup)
{
    std::vector<VectorPair> pairs;
    for (const Landmark &lm : landmarks)
    {
        const TemplateInfo &t = TEMPLATES[lm.id];
        if (std::isnan(t.lat) || std::isnan(t.lon))
        {
            printf("Attitude: %s har ingen koordinater (templates.cpp) - springes over\n", t.name);
            continue;
        }
        pairs.push_back(make_pair(lm.id, lm.center.x, lm.center.y, latlon_to_ecef(t.lat, t.lon), setup));
    }
    return pairs;
}

bool estimate_attitude(const std::vector<Landmark> &landmarks, const AttitudeSetup &setup,
                       Mat3 &A_hat, double &nadir_deg)
{
    std::vector<VectorPair> pairs = make_vector_pairs(landmarks, setup);

    if (pairs.size() < 2)
    {
        printf("Attitude: kræver mindst 2 landmarks med koordinater, har %d\n", (int)pairs.size());
        return false;
    }
    if (pairs.size() == 2)
        printf("Attitude: kun 2 landmarks - RANSAC kan ikke opdage et forkert match\n");

    if (!estimate_attitude_ransac(pairs, setup, RANSAC_THRESHOLD, A_hat))
    {
        printf("Attitude: RANSAC/TRIAD fandt ingen løsning\n");
        return false;
    }
    nadir_deg = compute_nadir_angle_deg(A_hat, setup.P_sat);
    return true;
}
