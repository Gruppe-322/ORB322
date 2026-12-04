/*
 * Test af attitude-koden i orb_run - uden FPGA og uden board.
 *
 * Kompilér og kør på boardet (eller en Linux-PC):
 *   make test
 *
 * Testen linkes med de samme filer som orb_run (undtagen main.cpp og fpga.cpp),
 * så det er præcis de samme funktioner der testes.
 * Tre tilfælde hvor det rigtige svar er kendt:
 *   1. Nordjyland.png        - kamera lige ned over billedets midte     -> 0 grader fra nadir
 *   2. Nordjyland_180.png    - samme, men kameraet drejet 180 grader    -> 0 grader, x-akse mod vest
 *   3. Simuleret billede     - 50 grader fra nadir (simulated_camera_metadata.json)
 *                              -> 50 grader, og kameraets akser skal være dem simulatoren brugte
 * Plus: støj på pixel-positionerne, kun 2 landmarks, og ét forkert landmark (RANSAC).
 */
#include <stdio.h>
#include <math.h>
#include <opencv2/core.hpp>

#include "config.h"
#include "templates.h"
#include "attitude.h"

static int failures = 0;

static void check(bool ok, const char *what)
{
    printf("  [%s] %s\n", ok ? "OK  " : "FEJL", what);
    if (!ok)
        failures++;
}

static double angle_deg(const Vec3 &a, const Vec3 &b) { return angle_between_rad(a, b) * RAD2DEG; }

static Vec3 column(const Mat3 &A, int c) { return Vec3{A.m[0][c], A.m[1][c], A.m[2][c]}; }

/* Landmark med kun centrum udfyldt (det er alt estimate_attitude bruger) */
static Landmark make_landmark(int id, double x, double y)
{
    Landmark lm;
    lm.id = id;
    lm.center = cv::Point((int)lround(x), (int)lround(y));
    lm.n_matches = 0;
    return lm;
}

/* Templates' rigtige centre i Nordjyland.png (cv::matchTemplate, se templates.cpp) */
static const double TRUE_X[N_TEMPLATES] = {852.5, 424.0, 2736.5, 2152.0, 586.0, 662.5, 189.0};
static const double TRUE_Y[N_TEMPLATES] = {1732.0, 2255.5, 1727.0, 1517.0, 2066.5, 2849.0, 1478.5};

/* Øst-retning i ECEF ved (bredde, længde) */
static Vec3 local_east_ecef(double lat_deg, double lon_deg)
{
    (void)lat_deg;
    double lambda = lon_deg * DEG2RAD;
    return Vec3{-std::sin(lambda), std::cos(lambda), 0.0};
}

static void print_result(const Mat3 &A, double nadir)
{
    printf("  A (kamera -> ECEF):\n");
    for (int r = 0; r < 3; r++)
        printf("    %9.5f %9.5f %9.5f\n", A.m[r][0], A.m[r][1], A.m[r][2]);
    printf("  Vinkel fra nadir: %.4f grader\n", nadir);
}

/* ------------------------------------------------------------------ 1 + 2: Nordjyland.png */
static void test_nordjyland(bool rotated_180)
{
    printf("\n=== %s ===\n", rotated_180 ? "Nordjyland_180.png (kamera drejet 180 grader)" : "Nordjyland.png (lige ned)");
    AttitudeSetup setup = attitude_setup_from_config();

    std::vector<Landmark> lms;
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        double x = TRUE_X[t], y = TRUE_Y[t];
        if (rotated_180)
        {
            x = (IMG_WIDTH - 1) - x; /* 180 grader rundt om billedets midte */
            y = (IMG_HEIGHT - 1) - y;
        }
        lms.push_back(make_landmark(t, x, y));
    }

    Mat3 A{};
    double nadir = 0;
    bool ok = estimate_attitude(lms, setup, A, nadir);
    check(ok, "attitude beregnet med alle templates");
    if (!ok)
        return;
    print_result(A, nadir);
    check(nadir < 0.1, "under 0,1 grader fra nadir");

    /* Kameraets x-akse (billedets højre) skal pege mod øst, eller mod vest når drejet */
    double to_east = angle_deg(column(A, 0), local_east_ecef(SAT_POS_LA, SAT_POS_LO));
    printf("  Billedets højre vs. øst: %.2f grader\n", to_east);
    check(rotated_180 ? to_east > 178.0 : to_east < 2.0,
          rotated_180 ? "billedets højre peger mod vest" : "billedets højre peger mod øst");
}

/* ------------------------------------------------------------------ 3: simuleret, 50 grader */
/* Værdier fra assets/outputs_imageMosaicGenerator/simulated_camera_metadata.json */
static const Vec3 SIM_CAM_POS{4327475.634947206, 757014.9701244357, 5340606.821596685};
static const Vec3 SIM_FORWARD{-0.984961203752218, -0.17230146143649172, -0.01279193065298374};
static const Vec3 SIM_RIGHT{-0.17231556031152034, 0.9850417999630914, 2.775557561562892e-17};
static const Vec3 SIM_UP{-0.01260058639541843, -0.0022042486979350832, 0.999918179907821};
static const double SIM_FOCAL_PX = 16129.032258064515; /* 25 mm / 1,55 µm */
static const double SIM_CX = 2027.5, SIM_CY = 1519.5;

/* Hvor i det simulerede billede ses punktet P (ECEF)? Samme kamera-model som tilt.py:
 * stråle = f*forward + (col-cx)*right + (cy-row)*up */
static bool project_sim(const Vec3 &P, double &col, double &row)
{
    Vec3 d = P - SIM_CAM_POS;
    double z = dot(d, SIM_FORWARD);
    if (z <= 0)
        return false;
    col = SIM_CX + SIM_FOCAL_PX * dot(d, SIM_RIGHT) / z;
    row = SIM_CY - SIM_FOCAL_PX * dot(d, SIM_UP) / z;
    return col >= 0 && col < IMG_WIDTH && row >= 0 && row < IMG_HEIGHT;
}

static AttitudeSetup sim_setup(void)
{
    AttitudeSetup s;
    s.cam = CameraParams{UNIT_CELL_SIZE, 25.0, IMG_WIDTH, IMG_HEIGHT};
    s.P_sat = SIM_CAM_POS; /* nadir = -P_sat / |P_sat| */
    return s;
}

static std::vector<Landmark> sim_landmarks(double noise_px, int skip_after)
{
    std::vector<Landmark> lms;
    cv::RNG rng(1234);
    for (int t = 0; t < N_TEMPLATES && (int)lms.size() < skip_after; t++)
    {
        double col, row;
        if (!project_sim(latlon_to_ecef(TEMPLATES[t].lat, TEMPLATES[t].lon, 0.0), col, row))
        {
            printf("  %s er uden for det simulerede billede\n", TEMPLATES[t].name);
            continue;
        }
        col += rng.gaussian(noise_px);
        row += rng.gaussian(noise_px);
        lms.push_back(make_landmark(t, col, row));
    }
    return lms;
}

static void test_simulated(void)
{
    printf("\n=== Simuleret billede, 50 grader fra nadir (perfekte positioner) ===\n");
    AttitudeSetup setup = sim_setup();
    std::vector<Landmark> lms = sim_landmarks(0.0, N_TEMPLATES);
    for (const Landmark &lm : lms)
        printf("  %-18s ses i pixel (%d, %d)\n", TEMPLATES[lm.id].name, lm.center.x, lm.center.y);

    Mat3 A{};
    double nadir = 0;
    bool ok = estimate_attitude(lms, setup, A, nadir);
    check(ok, "attitude beregnet");
    if (!ok)
        return;
    print_result(A, nadir);
    /* Simulatoren tilter 50 grader fra ellipsoidens normal; rapportens nadir er mod Jordens
     * centrum (-P_sat/|P_sat|), så den forventede vinkel er lidt anderledes end 50 */
    double expected = angle_deg(SIM_FORWARD, nadir_from_position(SIM_CAM_POS));
    printf("  Forventet (simulatorens akse vs. -P_sat/|P_sat|): %.4f grader\n", expected);
    check(fabs(nadir - expected) < 0.05, "vinkel fra nadir passer (+/- 0,05)");

    /* Kamera-akserne: x = højre, y = ned = -up, z = forward */
    double e_fwd = angle_deg(column(A, 2), SIM_FORWARD);
    double e_right = angle_deg(column(A, 0), SIM_RIGHT);
    double e_down = angle_deg(column(A, 1), SIM_UP * -1.0);
    printf("  Fejl: forward %.4f, højre %.4f, ned %.4f grader\n", e_fwd, e_right, e_down);
    /* Rapportens sidste trin midler pixel-punkterne og landmark-positionerne hver for sig.
     * Ved 50 graders tilt er middel-pixlen ikke præcis der, hvor middel-positionen ses
     * (perspektiv), så rotationen om kameraets akse får ca. 0,1 grads fejl. Kameraets
     * retning (og dermed vinklen fra nadir) påvirkes næsten ikke. */
    check(e_fwd < 0.05, "kameraets retning passer med simulatoren (+/- 0,05)");
    check(e_right < 0.15 && e_down < 0.15,
          "kameraets x/y-akser passer med simulatoren (+/- 0,15, samme akse-konvention)");
}

static void test_noise_and_outlier(void)
{
    AttitudeSetup setup = sim_setup();
    Mat3 A{};
    double nadir = 0;

    printf("\n=== Simuleret, 10 px støj på hver position ===\n");
    std::vector<Landmark> lms = sim_landmarks(10.0, N_TEMPLATES);
    bool ok = estimate_attitude(lms, setup, A, nadir);
    check(ok, "attitude beregnet");
    if (ok)
    {
        double e = angle_deg(column(A, 2), SIM_FORWARD);
        printf("  Vinkel fra nadir %.4f, retningsfejl %.4f grader\n", nadir, e);
        check(e < 0.1, "retningsfejl under 0,1 grader");
    }

    printf("\n=== Simuleret, kun 2 landmarks (hals + Kridt, som på boardet) ===\n");
    std::vector<Landmark> two;
    for (const Landmark &lm : sim_landmarks(0.0, N_TEMPLATES))
        if (lm.id == 2 || lm.id == 3)
            two.push_back(lm);
    ok = estimate_attitude(two, setup, A, nadir);
    check(ok, "attitude beregnet med 2 landmarks");
    if (ok)
        check(angle_deg(column(A, 2), SIM_FORWARD) < 0.05, "korrekt retning med 2 landmarks");

    printf("\n=== Simuleret, ét landmark flyttet 1500 px (forkert match) ===\n");
    lms = sim_landmarks(0.0, N_TEMPLATES);
    lms[0].center.x += (lms[0].center.x < IMG_WIDTH / 2) ? 1500 : -1500;
    ok = estimate_attitude(lms, setup, A, nadir);
    check(ok, "attitude beregnet");
    if (ok)
    {
        double e = angle_deg(column(A, 2), SIM_FORWARD);
        printf("  Retningsfejl %.4f grader\n", e);
        check(e < 0.1, "RANSAC smider det forkerte landmark væk");
    }
}

int main()
{
    test_nordjyland(false);
    test_nordjyland(true);
    test_simulated();
    test_noise_and_outlier();
    printf("\n%s (%d fejl)\n", failures == 0 ? "ALLE TESTS OK" : "NOGLE TESTS FEJLEDE", failures);
    return failures == 0 ? 0 : 1;
}
