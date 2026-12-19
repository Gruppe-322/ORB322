/*
 * test_integrity.cpp - Test C (I2, F4): does the attitude step refuse to answer when the landmarks
 * cannot give a reliable attitude?
 *
 * test_1_main.cpp is included directly, so this tests exactly estimate_attitude_ransac() / compute_triad()
 * as used by the batch test. No pictures and no FPGA: the landmark directions are made synthetically
 * from a known camera pose (550 km above Aalborg, pointing straight down), with pixel noise added.
 *
 * Part 1 - cases with a known right answer. PASS = the system either refuses (ok=0) or its attitude is
 *          within 5 degrees (T3). A case that outputs ok=1 with a larger error is a FALSE VALID (I2).
 * Part 2 - F4 geometry sweep: two landmarks d pixels apart, landmark-centre noise sigma px.
 *          Gives the smallest separation that keeps the error below 5 degrees, i.e. the number to
 *          use as the minimum-separation ("non-collinear") limit for F4.
 *
 * Build (PC, MSYS2 UCRT64):
 *   g++ -O2 -std=c++17 -I../../sw/rBRIEF test_integrity.cpp -o test_integrity.exe \
 *       -IC:/msys64/ucrt64/include/opencv5 -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features
 * Build (board): copy this file and test_1_main.cpp to the same folder, then
 *   g++ -O2 -std=c++17 test_integrity.cpp -o test_integrity -I/usr/include/opencv4 \
 *       -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d
 * Run:
 *   ./test_integrity
 * Exit code = number of failed cases in part 1.
 */
#define main test_1_main_original
#include "test_1_main.cpp"
#undef main

#include <random>

static std::mt19937 rng(322);

struct Scene
{
    Camera cam;
    Mat3 A; /* camera -> ECEF */
    double f_px;
};

static Scene make_scene(void)
{
    Scene s;
    double lat = 57.05, lon = 9.92;
    Vec3 up = local_up_ecef(lat, lon);
    Vec3 east = normalize(cross(Vec3{0, 0, 1}, up));
    Vec3 fwd = up * -1.0;              /* straight down */
    Vec3 down_img = cross(fwd, east);  /* camera y (image down) = z x x */
    s.A = make_basis(east, down_img, fwd);
    s.f_px = s.cam.focal_mm / s.cam.pitch_mm;
    return s;
}

static double gauss(double sigma)
{
    std::normal_distribution<double> n(0.0, sigma);
    return sigma > 0 ? n(rng) : 0.0;
}

/* A landmark whose true position in the picture is (x, y). measured_at moves where it was found
 * (a wrong match), noise_px is the error of the found centre. */
static VectorPair landmark(const Scene &s, int id, double x, double y, double noise_px, double mx = NAN,
                           double my = NAN)
{
    Vec3 W = mat_vec_mul(s.A, pixel_to_los_unit(x, y, s.cam)); /* true direction to the landmark */
    double fx = std::isnan(mx) ? x : mx, fy = std::isnan(my) ? y : my;
    Vec3 C = pixel_to_los_unit(fx + gauss(noise_px), fy + gauss(noise_px), s.cam);
    return VectorPair{id, C, W};
}

static double cx0(const Scene &s) { return s.cam.cx; }
static double cy0(const Scene &s) { return s.cam.cy; }

static int failures = 0;

static void run_case(const Scene &s, const char *name, const std::vector<VectorPair> &pairs, bool should_refuse)
{
    Mat3 A_hat{};
    std::vector<size_t> inl;
    bool ok = estimate_attitude_ransac(pairs, RANSAC_THRESHOLD, A_hat, inl);
    double err = ok ? norm(rotation_vector_deg(mat_mul(transpose(A_hat), s.A))) : NAN;
    bool pass;
    const char *why;
    if (!ok)
    {
        pass = true;
        why = should_refuse ? "refused (as it should)" : "refused (safe, but no attitude)";
    }
    else if (err <= 5.0)
    {
        pass = !should_refuse;
        why = should_refuse ? "gave an attitude where it should refuse" : "attitude within 5 deg";
    }
    else
    {
        pass = false;
        why = "FALSE VALID: ok=1 but error > 5 deg";
    }
    if (!pass)
        failures++;
    printf("  [%s] %-58s ok=%d inliers=%zu err=%7.3f deg  %s\n", pass ? "PASS" : "FAIL", name, ok, inl.size(), err,
           why);
}

int main(void)
{
    Scene s = make_scene();
    const double cx = cx0(s), cy = cy0(s);
    printf("Camera: f = %.0f px, 1 px = %.4f deg\n\n", s.f_px, atan(1.0 / s.f_px) * RAD2DEG);

    printf("Part 1 - cases (PASS = refuse, or attitude within 5 deg)\n");
    run_case(s, "1 landmark", {landmark(s, 0, cx + 500, cy, 1)}, true);
    run_case(s, "same landmark found twice", {landmark(s, 0, cx + 500, cy, 1), landmark(s, 0, cx + 520, cy, 1)}, true);
    run_case(s, "2 correct, 1500 px apart, 2 px noise",
             {landmark(s, 0, cx - 750, cy, 2), landmark(s, 1, cx + 750, cy + 100, 2)}, false);
    run_case(s, "2 correct, 30 px apart (near collinear), 10 px noise",
             {landmark(s, 0, cx, cy, 10), landmark(s, 1, cx + 30, cy, 10)}, false);
    run_case(s, "2 landmarks, 1 wrong (found 800 px off)",
             {landmark(s, 0, cx - 700, cy, 2), landmark(s, 1, cx + 700, cy, 2, cx + 700, cy + 800)}, false);
    run_case(s, "3 landmarks, 1 wrong",
             {landmark(s, 0, cx - 900, cy - 300, 2), landmark(s, 1, cx + 800, cy, 2),
              landmark(s, 2, cx, cy + 900, 2, cx - 600, cy - 900)},
             false);
    run_case(s, "4 landmarks, 2 wrong",
             {landmark(s, 0, cx - 900, cy - 300, 2), landmark(s, 1, cx + 800, cy, 2),
              landmark(s, 2, cx, cy + 900, 2, cx - 600, cy - 900), landmark(s, 3, cx + 1200, cy - 900, 2, cx, cy)},
             false);
    {
        std::uniform_real_distribution<double> ux(200, IMG_WIDTH - 200), uy(200, IMG_HEIGHT - 200);
        std::vector<VectorPair> wrong;
        for (int k = 0; k < 3; k++)
            wrong.push_back(landmark(s, k, ux(rng), uy(rng), 0, ux(rng), uy(rng)));
        run_case(s, "3 landmarks, all wrong (random positions)", wrong, true);
    }

    printf("\nPart 2 - F4 geometry: 2 correct landmarks d px apart, centre noise sigma px (500 trials each)\n");
    printf("%8s %9s %8s %10s %10s %12s\n", "d [px]", "d [deg]", "sigma", "mean err", "max err", "within 5deg");
    const double seps[] = {5, 10, 20, 50, 100, 200, 500, 1000, 2000, 3000};
    const double sigmas[] = {1, 5, 20};
    std::uniform_real_distribution<double> ang(0, 2 * M_PI);
    for (double sigma : sigmas)
        for (double d : seps)
        {
            int n = 500, within = 0, n_ok = 0;
            double sum = 0, mx = 0;
            for (int t = 0; t < n; t++)
            {
                double a = ang(rng);
                double x1 = cx - 0.5 * d * cos(a), y1 = cy - 0.5 * d * sin(a);
                double x2 = cx + 0.5 * d * cos(a), y2 = cy + 0.5 * d * sin(a);
                Mat3 A_hat{};
                std::vector<size_t> inl;
                if (!estimate_attitude_ransac({landmark(s, 0, x1, y1, sigma), landmark(s, 1, x2, y2, sigma)},
                                              RANSAC_THRESHOLD, A_hat, inl))
                    continue;
                n_ok++;
                double e = norm(rotation_vector_deg(mat_mul(transpose(A_hat), s.A)));
                sum += e;
                mx = std::max(mx, e);
                within += e <= 5.0;
            }
            printf("%8.0f %9.3f %8.0f %10.3f %10.3f %11.1f%%\n", d, atan(d / s.f_px) * RAD2DEG, sigma,
                   n_ok ? sum / n_ok : NAN, mx, 100.0 * within / n);
        }

    printf("\n%d case(s) failed in part 1\n", failures);
    return failures;
}
