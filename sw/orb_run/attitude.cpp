/* attitude.cpp - koordinat-omregning, TRIAD, RANSAC og nadir-vinkel */
#include "attitude.h"
#include "config.h"
#include "templates.h"

#include <limits>
#include <stdio.h>

/* WGS84-ellipsoiden (samme jordmodel som simulatoren i tools/imageMosaicGenerator) */
static const double WGS84_A = 6378137.0;                    /* halve storakse [m] */
static const double WGS84_F = 1.0 / 298.257223563;          /* fladtrykning */
static const double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);   /* excentricitet i anden */

/* Ét landmark set fra to sider: fra kameraet og fra satellitten */
struct VectorPair
{
    int id;     /* landmark-id (så RANSAC ikke parrer en landmark med sig selv) */
    Vec3 C_hat; /* enhedsvektor i kameraets koordinater (sigtelinje til landmark) */
    Vec3 W_hat; /* enhedsvektor i ECEF (fra satellit til landmark) */
};

/* ======================================================================
 * Koordinat-omregning
 * ====================================================================== */

/* N = afstanden fra jordaksen langs ellipsoidens normal, ved den bredde. */
Vec3 latlon_to_ecef(double lat_deg, double lon_deg, double height_m)
{
    double phi = lat_deg * DEG2RAD;
    double lambda = lon_deg * DEG2RAD;
    double N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * std::sin(phi) * std::sin(phi));
    return {(N + height_m) * std::cos(phi) * std::cos(lambda),
            (N + height_m) * std::cos(phi) * std::sin(lambda),
            (N * (1.0 - WGS84_E2) + height_m) * std::sin(phi)};
}

Vec3 local_up_ecef(double lat_deg, double lon_deg)
{
    double phi = lat_deg * DEG2RAD;
    double lambda = lon_deg * DEG2RAD;
    return {std::cos(phi) * std::cos(lambda), std::cos(phi) * std::sin(lambda), std::sin(phi)};
}

/* Pixel (x, y) -> enhedsvektor i kameraets koordinater
 * +x til højre, +y nedad, +z ud langs kameraets akse. (0, 0) er midten af billedet. */
static Vec3 pixel_to_los_unit(double x_raw, double y_raw, const CameraParams &cam)
{
    double cx = (cam.width_px - 1.0) * 0.5;  /* 2027,5 */
    double cy = (cam.height_px - 1.0) * 0.5; /* 1519,5 */
    double d_x = (x_raw - cx) * cam.pixel_pitch_mm;
    double d_y = (y_raw - cy) * cam.pixel_pitch_mm;
    return normalize(Vec3{d_x, d_y, cam.focal_length_mm});
}

/* Landmark og satellit i ECEF -> enhedsvektor fra satellit til landmark */
static Vec3 landmark_to_rel_unit(const Vec3 &P_landmark, const Vec3 &P_sat)
{
    return normalize(P_landmark - P_sat);
}

/* ======================================================================
 * TRIAD og RANSAC
 * ====================================================================== */

/* TRIAD med to vektorpar -> rotationsmatrix A_hat (kamera -> ECEF) */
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
 * Returnerer indeks på inliers for det bedste gæt: færrest outliers vinder;
 * ved lighed vinder mindst samlet fejl. */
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

            std::vector<size_t> current_inliers;
            size_t outliers = 0;
            double inlier_error_sum = 0.0;

            /* Test alle observationer mod gættet */
            for (size_t k = 0; k < N; ++k)
            {
                Vec3 W_pred = mat_vec_mul(A_cand, pairs[k].C_hat);
                double err_rad = angle_between_rad(W_pred, pairs[k].W_hat);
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

/* Gennemsnit af C_hat og W_hat for pairs[idx[from]] .. pairs[idx[to - 1]], som ét vektorpar */
static VectorPair average_pair(const std::vector<VectorPair> &pairs, const std::vector<size_t> &idx,
                               size_t from, size_t to, int id)
{
    Vec3 avg_C{0, 0, 0}, avg_W{0, 0, 0};
    for (size_t k = from; k < to; ++k)
    {
        avg_C = avg_C + pairs[idx[k]].C_hat;
        avg_W = avg_W + pairs[idx[k]].W_hat;
    }
    return VectorPair{id, normalize(avg_C), normalize(avg_W)};
}

/* RANSAC + endelig TRIAD på to gennemsnitlige inlier-grupper */
static bool estimate_attitude_ransac(const std::vector<VectorPair> &pairs,
                                     double inlier_thresh_deg, Mat3 &best_A_final)
{
    if (pairs.size() < 2)
        return false;

    std::vector<size_t> inliers = find_best_inliers(pairs, inlier_thresh_deg * DEG2RAD);
    if (inliers.size() < 2)
        return false;

    /* Sorter inliers efter x på sensoren og del dem i to grupper,
     * så de to gennemsnitsvektorer ikke peger i næsten samme retning */
    std::sort(inliers.begin(), inliers.end(),
              [&pairs](size_t a, size_t b) { return pairs[a].C_hat.x < pairs[b].C_hat.x; });

    size_t mid = inliers.size() / 2;
    VectorPair group1 = average_pair(pairs, inliers, 0, mid, -1);
    VectorPair group2 = average_pair(pairs, inliers, mid, inliers.size(), -2);
    return compute_triad(group1, group2, best_A_final);
}

/* Vinkel mellem kameraets retning og nadir.
 * nadir_ecef = enhedsvektor lige ned (minus ellipsoidens normal under satellitten) */
static double compute_nadir_angle_deg(const Mat3 &A_hat, const Vec3 &nadir_ecef)
{
    /* Kameraets akse i ECEF = A_hat * [0, 0, 1] = 3. søjle i A_hat */
    Vec3 v_cam = normalize(Vec3{A_hat.m[0][2], A_hat.m[1][2], A_hat.m[2][2]});
    return angle_between_rad(v_cam, nadir_ecef) * RAD2DEG;
}

/* ======================================================================
 * Samlet
 * ====================================================================== */

AttitudeSetup attitude_setup(double lat_deg, double lon_deg, double alt_m)
{
    AttitudeSetup s;
    s.cam = CameraParams{UNIT_CELL_SIZE, FOCAL_LENGTH, IMG_WIDTH, IMG_HEIGHT};
    s.P_sat = latlon_to_ecef(lat_deg, lon_deg, alt_m);
    s.nadir_ecef = local_up_ecef(lat_deg, lon_deg) * -1.0;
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
        VectorPair vp;
        vp.id = lm.id;
        vp.C_hat = pixel_to_los_unit(lm.center.x, lm.center.y, setup.cam);
        vp.W_hat = landmark_to_rel_unit(latlon_to_ecef(t.lat, t.lon), setup.P_sat);
        pairs.push_back(vp);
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

    if (!estimate_attitude_ransac(pairs, RANSAC_THRESHOLD, A_hat))
    {
        printf("Attitude: RANSAC/TRIAD fandt ingen løsning\n");
        return false;
    }
    nadir_deg = compute_nadir_angle_deg(A_hat, setup.nadir_ecef);
    return true;
}
