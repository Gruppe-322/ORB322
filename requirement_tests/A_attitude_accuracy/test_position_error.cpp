/*
 * test_position_error.cpp - Test A, sweep 5 (F3): how much does an error in the satellite position
 * (the position AAUSAT6 gives the system) change the attitude estimate?
 *
 * test_1_main.cpp is included directly, so detection, matching and TRIAD+RANSAC are exactly the same code.
 * Each picture is processed ONCE (the slow part). The found landmarks are then reused for every
 * position error: only the reference vectors W = landmark - position are recomputed, with the position
 * moved by the error, and the attitude is estimated again. Offset 0 reproduces test_1_main's result.
 *
 * Directions are local at the sub-satellite point: north (~ along-track for AAUSAT6's near-polar orbit),
 * east (~ cross-track) and up (altitude error). Each offset is tested in + and - direction.
 *
 * Build (PC, MSYS2 UCRT64, software only):
 *   g++ -O2 -std=c++17 -I../../sw/rBRIEF test_position_error.cpp -o test_position_error.exe \
 *       -IC:/msys64/ucrt64/include/opencv5 -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features
 * Build (board): copy this file and test_1_main.cpp to the same folder, then
 *   g++ -O2 -std=c++17 test_position_error.cpp -o test_position_error -I/usr/include/opencv4 \
 *       -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d
 * Run:
 *   ./test_position_error --sw --csv position_error.csv ../../test_images/attitude_20rolls
 *   ./test_position_error --sw --offsets-km 0,1,5,10,50 --csv pos.csv <pictures or folders>
 * Options as test_1_main (--hw/--sw, --templates, --fast-threshold, --max-distance, --min-matches) plus
 *   --offsets-km LIST   position errors to test (default 0,0.1,0.5,1,2,5,10,20,50)
 *   --csv FILE          one row per picture x direction x offset (default position_error.csv)
 * The summary at the end gives, per offset, the mean and largest attitude error and how many
 * estimates stayed within 5 degrees (T3). The answer to F3 is the largest offset where all stay within.
 */
#define main test_1_main_original
#include "test_1_main.cpp"
#undef main

static std::vector<double> parse_list(const std::string &s)
{
    std::vector<double> v;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
        if (!item.empty())
            v.push_back(atof(item.c_str()));
    return v;
}

struct OffsetAcc
{
    int n = 0, n_ok = 0, n_within = 0;
    double sum = 0, max = 0;
};

int main(int argc, char **argv)
{
    Options opt;
    std::string csv_path = "position_error.csv";
    std::vector<double> offsets_km = {0, 0.1, 0.5, 1, 2, 5, 10, 20, 50};
    std::vector<std::string> inputs;
    for (int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        auto next = [&](void) -> const char * {
            if (i + 1 >= argc)
            {
                printf("Missing value after %s\n", a.c_str());
                exit(1);
            }
            return argv[++i];
        };
        if (a == "--hw")
            opt.use_hw = true;
        else if (a == "--sw")
            opt.use_hw = false;
        else if (a == "--csv")
            csv_path = next();
        else if (a == "--templates")
            opt.template_dir = next();
        else if (a == "--offsets-km")
            offsets_km = parse_list(next());
        else if (a == "--fast-threshold")
            opt.fast_threshold = atoi(next());
        else if (a == "--max-distance")
            opt.max_distance = atoi(next());
        else if (a == "--min-matches")
            opt.min_matches = atoi(next());
        else if (a.rfind("--", 0) == 0)
        {
            printf("Unknown option: %s (see the comment at the top of the file)\n", a.c_str());
            return 1;
        }
        else
            inputs.push_back(a);
    }
    if (inputs.empty())
    {
        printf("Usage: %s [--hw|--sw] [--offsets-km 0,1,5] [--csv FILE] picture_or_folder ...\n", argv[0]);
        return 1;
    }

    if (opt.use_hw)
    {
#if HAVE_HW
        if (!hw_open())
            return 1;
#else
        printf("--hw needs the board (Linux). Use --sw.\n");
        return 1;
#endif
    }
    else
    {
        if (opt.template_dir.empty())
            opt.template_dir = (fs::path(argv[0]).parent_path() / "../../hw/templates").string();
        if (!load_templates(opt.template_dir))
        {
            printf("Could not find the template files. Give --templates <repo>/hw/templates\n");
            return 1;
        }
        init_rotated_pattern();
    }

    FILE *csv = fopen(csv_path.c_str(), "w");
    if (!csv)
    {
        printf("Could not write %s\n", csv_path.c_str());
        return 1;
    }
    fprintf(csv, "image,pose_tag,nadir_true_deg,roll_deg,n_found,n_correct,direction,offset_km,ok,"
                 "att_err_deg,err_x_deg,err_y_deg,err_roll_deg\n");

    const char *dir_names[6] = {"north+", "north-", "east+", "east-", "up+", "up-"};
    std::map<double, OffsetAcc> acc;
    std::vector<fs::path> images = collect_images(inputs);
    printf("Mode: %s   pictures: %d   offsets: %d\n", opt.use_hw ? "FPGA" : "software", (int)images.size(),
           (int)offsets_km.size());

    for (const fs::path &p : images)
    {
        Truth truth;
        fs::path meta = find_metadata(p);
        if (meta.empty() || !load_truth(meta, truth))
        {
            printf("%-40s skipped: no/invalid metadata\n", p.filename().string().c_str());
            continue;
        }
        Result r = process_image(p, truth, opt); /* detection + matching, once */
        double nadir_true = angle_between_rad(truth.forward, truth.nadir) * RAD2DEG;
        printf("%-36s found %d correct %d", r.image.c_str(), r.n_found, r.n_correct);
        if (!r.error.empty() && r.error != "fewer_than_2_landmarks" && r.error != "ransac_failed")
        {
            printf("  ERROR %s\n", r.error.c_str());
            continue;
        }

        Vec3 up = local_up_ecef(truth.sub_lat, truth.sub_lon);
        Vec3 east = normalize(cross(Vec3{0, 0, 1}, up));
        Vec3 north = cross(up, east);
        Vec3 dirs[6] = {north, north * -1.0, east, east * -1.0, up, up * -1.0};

        for (double km : offsets_km)
            for (int d = 0; d < 6; d++)
            {
                if (km == 0 && d > 0)
                    continue; /* offset 0 is the same in every direction */
                Vec3 P_est = truth.P_sat + dirs[d] * (km * 1000.0);
                std::vector<VectorPair> pairs;
                for (const LandmarkRow &l : r.lms)
                    if (l.found)
                        pairs.push_back(VectorPair{
                            l.id, pixel_to_los_unit(l.center.x, l.center.y, truth.cam),
                            normalize(latlon_to_ecef(TEMPLATES[l.id].lat, TEMPLATES[l.id].lon) - P_est)});
                Mat3 A_hat{};
                std::vector<size_t> inl;
                bool ok = pairs.size() >= 2 && estimate_attitude_ransac(pairs, RANSAC_THRESHOLD, A_hat, inl);
                Vec3 rv{NAN, NAN, NAN};
                double err = NAN;
                if (ok)
                {
                    rv = rotation_vector_deg(mat_mul(transpose(A_hat), truth.A_true));
                    err = norm(rv);
                }
                fprintf(csv, "%s,%s,%.4f,%.4f,%d,%d,%s,%g,%d,%.5f,%.5f,%.5f,%.5f\n", r.image.c_str(),
                        r.pose_tag.c_str(), nadir_true, truth.roll, r.n_found, r.n_correct,
                        km == 0 ? "none" : dir_names[d], km, ok, err, rv.x, rv.y, rv.z);
                OffsetAcc &a = acc[km];
                a.n++;
                if (ok)
                {
                    a.n_ok++;
                    a.sum += err;
                    a.max = std::max(a.max, err);
                    a.n_within += err <= 5.0;
                }
            }
        fflush(csv);
        printf("\n");
    }
    fclose(csv);

    printf("\n=== Attitude error vs. position error (all directions) ===\n");
    printf("%10s %7s %8s %14s %13s %12s\n", "offset_km", "n", "output", "mean_err[deg]", "max_err[deg]", "within_5deg");
    for (const auto &kv : acc)
    {
        const OffsetAcc &a = kv.second;
        printf("%10g %7d %7.0f%% %14.3f %13.3f %11.0f%%\n", kv.first, a.n, 100.0 * a.n_ok / std::max(1, a.n),
               a.n_ok ? a.sum / a.n_ok : NAN, a.max, 100.0 * a.n_within / std::max(1, a.n));
    }
    printf("Saved: %s\n", csv_path.c_str());
    return 0;
}
