/*
 * Batch-run the existing orb_run executable on a generated blur folder.
 * Build: g++ -std=c++17 -O2 -Wall -Wextra Blur_test.cpp -o Blur_test
 * Run:   sudo ./Blur_test path/to/motion_blur_run
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unistd.h>
#include <sys/wait.h>
#include <vector>

namespace fs = std::filesystem;

struct TemplateResult
{
    std::string name;
    bool found;
    int matches;
    int retained;
    int x;
    int y;
};

struct ImageResult
{
    fs::path path;
    fs::path relative_path;
    std::string mosaic;
    double start_tilt;
    double roll;
    double blur;
    double satellite_latitude;
    double satellite_longitude;
    double satellite_altitude;
    int step;
    int exit_code;
    int keypoints;
    double nadir;
    bool has_keypoints;
    bool has_nadir;
    std::vector<TemplateResult> templates;
};

static std::string csv(const std::string &text)
{
    std::string result = "\"";
    for (char c : text)
    {
        if (c == '"')
            result += "\"\"";
        else
            result += c;
    }
    return result + '"';
}

static std::string trim(const std::string &text)
{
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos)
        return "";
    return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

static bool json_number(const std::string &json, const std::string &key, double &value)
{
    const std::regex pattern(
        "\"" + key +
        "\"\\s*:\\s*([-+]?(?:[0-9]+\\.?[0-9]*|\\.[0-9]+)(?:[eE][-+]?[0-9]+)?)");
    std::smatch match;
    if (!std::regex_search(json, match, pattern))
        return false;
    try
    {
        value = std::stod(match[1].str());
    }
    catch (const std::exception &)
    {
        return false;
    }
    return std::isfinite(value);
}

static bool json_string(const std::string &json, const std::string &key, std::string &value)
{
    const std::regex pattern("\"" + key + "\"\\s*:\\s*\"([^\"]*)\"");
    std::smatch match;
    if (!std::regex_search(json, match, pattern))
        return false;
    value = match[1].str();
    return !value.empty();
}

static fs::path sidecar_for(const fs::path &image)
{
    std::string name = image.filename().string();
    name.replace(0, 4, "sim_metadata_");
    fs::path sidecar = image.parent_path() / name;
    sidecar.replace_extension(".json");
    return sidecar;
}

static bool read_metadata(const fs::path &sidecar, ImageResult &image)
{
    std::ifstream input(sidecar);
    if (!input)
        return false;
    const std::string json(
        (std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    double step = 0.0;
    if (!json_string(json, "mosaic_selection", image.mosaic) ||
        !json_number(json, "start_off_nadir_deg", image.start_tilt) ||
        !json_number(json, "roll_deg", image.roll) ||
        !json_number(json, "blur_angle_deg", image.blur) ||
        !json_number(json, "subpoint_latitude_deg", image.satellite_latitude) ||
        !json_number(json, "subpoint_longitude_deg", image.satellite_longitude) ||
        !json_number(json, "altitude_m", image.satellite_altitude) ||
        !json_number(json, "increment_number", step) ||
        image.satellite_latitude < -90.0 || image.satellite_latitude > 90.0 ||
        image.satellite_longitude < -180.0 || image.satellite_longitude > 180.0 ||
        image.satellite_altitude <= 0.0 ||
        step < 0 || std::floor(step) != step)
        return false;
    image.step = static_cast<int>(step);
    return true;
}

static std::vector<ImageResult> find_images(const fs::path &root)
{
    std::vector<ImageResult> images;
    std::error_code error;
    for (fs::recursive_directory_iterator it(root, error), end; it != end; it.increment(error))
    {
        if (error)
            throw fs::filesystem_error("Could not scan input folder", root, error);
        const fs::path path = it->path();
        if (it->is_directory(error) && path.filename() == "Blur_test_results")
        {
            it.disable_recursion_pending();
            continue;
        }
        const std::string name = path.filename().string();
        if (!it->is_regular_file(error) || path.extension() != ".png" ||
            name.rfind("sim_", 0) != 0 || name.find("_blur_step_") == std::string::npos)
            continue;

        ImageResult image{};
        image.path = path;
        image.relative_path = path.lexically_relative(root);
        if (!read_metadata(sidecar_for(path), image))
            throw std::runtime_error("Missing or invalid sidecar for " + path.string());
        images.push_back(image);
    }
    std::sort(images.begin(), images.end(), [](const ImageResult &a, const ImageResult &b) {
        return std::tie(a.mosaic, a.start_tilt, a.blur, a.roll, a.step, a.relative_path) <
               std::tie(b.mosaic, b.start_tilt, b.blur, b.roll, b.step, b.relative_path);
    });
    return images;
}

static std::string shell_quote(const std::string &text)
{
    std::string quoted = "'";
    for (char c : text)
    {
        if (c == '\'')
            quoted += "'\\''";
        else
            quoted += c;
    }
    return quoted + "'";
}

static std::string number_argument(double value)
{
    std::ostringstream text;
    text << std::setprecision(std::numeric_limits<double>::max_digits10) << value;
    return shell_quote(text.str());
}

static std::string run_orb(const fs::path &orb_run, const ImageResult &image,
                           const fs::path &output_dir, int &exit_code)
{
    const std::string command = "cd " + shell_quote(output_dir.string()) + " && " +
                                shell_quote(orb_run.string()) + " " +
                                shell_quote(image.path.string()) + " " +
                                number_argument(image.satellite_latitude) + " " +
                                number_argument(image.satellite_longitude) + " " +
                                number_argument(image.satellite_altitude) + " 2>&1";
    FILE *pipe = popen(command.c_str(), "r");
    if (!pipe)
        throw std::runtime_error("Could not start orb_run");

    std::string output;
    char buffer[4096];
    while (fgets(buffer, sizeof(buffer), pipe))
        output += buffer;
    const int status = pclose(pipe);
    exit_code = status != -1 && WIFEXITED(status) ? WEXITSTATUS(status) : 1;
    return output;
}

static bool confirms_satellite_position(const std::string &output, const ImageResult &image)
{
    static const std::regex position_pattern(
        R"(Satellit:\s*([-+]?[0-9]*\.?[0-9]+)\s+N,\s*([-+]?[0-9]*\.?[0-9]+)\s+E,\s*([-+]?[0-9]*\.?[0-9]+)\s+m\s+\(fra kommandolinjen\))");
    std::smatch match;
    if (!std::regex_search(output, match, position_pattern))
        return false;

    const double latitude = std::stod(match[1].str());
    const double longitude = std::stod(match[2].str());
    const double altitude = std::stod(match[3].str());
    return std::abs(latitude - image.satellite_latitude) <= 0.00000051 &&
           std::abs(longitude - image.satellite_longitude) <= 0.00000051 &&
           std::abs(altitude - image.satellite_altitude) <= 0.51;
}

static bool find_number(const std::string &text, const std::regex &pattern, double &value)
{
    std::smatch match;
    if (!std::regex_search(text, match, pattern))
        return false;
    value = std::stod(match[1].str());
    return std::isfinite(value);
}

static std::vector<TemplateResult> parse_templates(const std::string &output)
{
    static const std::regex found(
        R"(^(.{1,18})\s+([0-9]+)\s+matches,\s*([0-9]+)\s+beholdt,\s*centrum\s*\(([0-9]+),\s*([0-9]+)\)\s*$)");
    static const std::regex missing(
        R"(^(.{1,18})\s+ikke fundet\s+\(([0-9]+)\s+matches,\s*([0-9]+)\s+efter filtrering\)\s*$)");
    std::vector<TemplateResult> templates;
    std::istringstream lines(output);
    std::string line;
    while (std::getline(lines, line))
    {
        std::smatch match;
        if (std::regex_match(line, match, found))
            templates.push_back({trim(match[1]), true, std::stoi(match[2]),
                                 std::stoi(match[3]), std::stoi(match[4]),
                                 std::stoi(match[5])});
        else if (std::regex_match(line, match, missing))
            templates.push_back({trim(match[1]), false, std::stoi(match[2]),
                                 std::stoi(match[3]), -1, -1});
    }
    return templates;
}

static std::string template_summary(const std::vector<TemplateResult> &templates)
{
    std::ostringstream text;
    bool first = true;
    for (const TemplateResult &item : templates)
    {
        if (!first)
            text << "; ";
        first = false;
        text << item.name << ' ';
        if (item.found)
            text << item.matches << " matches, " << item.retained << " kept, ("
                 << item.x << ',' << item.y << ')';
        else
            text << "not found (" << item.matches << " matches, "
                 << item.retained << " kept)";
    }
    return text.str();
}

using Groups =
    std::map<std::tuple<std::string, double, double>, std::vector<const ImageResult *>>;

static void write_averages(std::ofstream &out, const Groups &groups,
                           const std::set<std::string> &template_names)
{
    for (const auto &group : groups)
    {
        const auto &images = group.second;
        const std::string &mosaic = std::get<0>(group.first);
        const double start_tilt = std::get<1>(group.first);
        const double blur_angle = std::get<2>(group.first);
        double keypoints = 0, nadir = 0, error = 0, templates_found = 0;
        int keypoint_samples = 0, nadir_samples = 0;
        std::set<double> rolls;
        for (const ImageResult *image : images)
        {
            rolls.insert(image->roll);
            if (image->has_keypoints)
            {
                keypoints += image->keypoints;
                ++keypoint_samples;
            }
            if (image->has_nadir)
            {
                nadir += image->nadir;
                error += std::abs(image->nadir - image->start_tilt);
                ++nadir_samples;
            }
            templates_found += std::count_if(
                image->templates.begin(), image->templates.end(),
                [](const TemplateResult &item) { return item.found; });
        }

        out << csv(mosaic) << ',' << start_tilt << ',' << blur_angle << ','
            << rolls.size() << ',';
        bool first_roll = true;
        for (double roll : rolls)
        {
            if (!first_roll)
                out << ';';
            first_roll = false;
            out << roll;
        }
        out << ',' << images.size() << ',';
        if (keypoint_samples)
            out << keypoints / keypoint_samples;
        out << ',';
        out << templates_found / images.size();
        out << ',';
        if (nadir_samples)
            out << nadir / nadir_samples << ',' << error / nadir_samples;
        else
            out << ',';
        out << ',';

        std::ostringstream details;
        bool first = true;
        for (const std::string &name : template_names)
        {
            int found_count = 0;
            double matches = 0, retained = 0, x = 0, y = 0;
            int centers = 0, observations = 0;
            for (const ImageResult *image : images)
            {
                for (const TemplateResult &item : image->templates)
                {
                    if (item.name != name)
                        continue;
                    ++observations;
                    matches += item.matches;
                    retained += item.retained;
                    if (item.found)
                    {
                        ++found_count;
                        ++centers;
                        x += item.x;
                        y += item.y;
                    }
                }
            }
            if (!first)
                details << "; ";
            first = false;
            details << name << " found " << found_count << '/' << images.size();
            if (observations)
                details << ", avg matches " << matches / observations
                        << ", avg kept " << retained / observations;
            if (centers)
                details << ", avg center (" << x / centers << ',' << y / centers << ')';
        }
        out << csv(details.str()) << '\n';
    }
}

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <blur-run-folder>\n";
        return 2;
    }
    try
    {
        const fs::path root = fs::canonical(argv[1]);
        const fs::path orb_run = fs::canonical("./orb_run");
        if (!fs::is_directory(root) || access(orb_run.c_str(), X_OK) != 0)
            throw std::runtime_error("Run from the folder containing executable orb_run.");

        std::vector<ImageResult> images = find_images(root);
        if (images.empty())
            throw std::runtime_error("No generated blur-step PNGs found.");

        const fs::path output_dir = root / "Blur_test_results";
        fs::create_directories(output_dir);
        std::ofstream results(output_dir / "results.csv");
        std::ofstream averages(output_dir / "averages.csv");
        if (!results || !averages)
            throw std::runtime_error("Could not create result CSV files.");
        results << "image,mosaic,start_tilt_deg,roll_deg,blur_angle_deg,step,keypoints,"
                   "templates_found,nadir_deg,absolute_error_deg,templates,orb_exit_code\n";

        static const std::regex keypoint_pattern(R"(Keypoints:\s*([0-9]+))");
        static const std::regex nadir_pattern(
            R"(Vinkel fra nadir:\s*([-+]?[0-9]*\.?[0-9]+)\s*grader)");
        std::set<std::string> template_names;
        int failures = 0;
        for (ImageResult &image : images)
        {
            std::cout << image.relative_path.generic_string() << " ... " << std::flush;
            const std::string output = run_orb(orb_run, image, output_dir, image.exit_code);
            if (!confirms_satellite_position(output, image))
                throw std::runtime_error(
                    "orb_run did not confirm the satellite position from the JSON sidecar for " +
                    image.relative_path.string() + "; refusing to accept its results.");
            double value = 0;
            image.has_keypoints = find_number(output, keypoint_pattern, value);
            image.keypoints = image.has_keypoints ? static_cast<int>(value) : 0;
            image.has_nadir = find_number(output, nadir_pattern, image.nadir);
            image.templates = parse_templates(output);
            if (image.exit_code != 0 || !image.has_keypoints || !image.has_nadir)
                ++failures;
            const std::string details = template_summary(image.templates);
            for (const TemplateResult &item : image.templates)
                template_names.insert(item.name);

            const int found_count = static_cast<int>(std::count_if(
                image.templates.begin(), image.templates.end(),
                [](const TemplateResult &item) { return item.found; }));
            std::cout << "keypoints " << (image.has_keypoints ? std::to_string(image.keypoints) : "n/a")
                      << ", templates found " << found_count << '/' << image.templates.size();
            if (image.has_nadir)
                std::cout << ", nadir " << image.nadir << " deg";
            std::cout << '\n' << "  " << details << '\n';

            results << csv(image.relative_path.generic_string()) << ',' << csv(image.mosaic) << ','
                    << image.start_tilt << ',' << image.roll << ',' << image.blur << ','
                    << image.step << ',';
            if (image.has_keypoints)
                results << image.keypoints;
            results << ',' << found_count << ',';
            if (image.has_nadir)
                results << image.nadir << ','
                        << std::abs(image.nadir - image.start_tilt);
            else
                results << ',';
            results << ',' << csv(details) << ',' << image.exit_code << '\n';
        }

        averages << "mosaic,start_tilt_deg,blur_angle_deg,roll_count,rolls,"
                    "image_count,avg_keypoints,avg_templates_found,"
                    "avg_nadir_deg,avg_absolute_error_deg,template_averages\n";
        Groups by_mosaic_tilt_blur;
        for (const ImageResult &image : images)
            by_mosaic_tilt_blur[{image.mosaic, image.start_tilt, image.blur}].push_back(&image);
        write_averages(averages, by_mosaic_tilt_blur, template_names);
        std::cout << "\nResults: " << output_dir << "\n"
                  << "Processed " << images.size() << " images with the existing orb_run.\n";
        return failures == 0 ? 0 : 1;
    }
    catch (const std::exception &error)
    {
        std::cerr << "Blur_test failed: " << error.what() << '\n';
        return 1;
    }
}
