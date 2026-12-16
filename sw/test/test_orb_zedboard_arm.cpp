// Run the single-template ORB pipeline once and report stage timings.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>

using namespace cv;
using namespace std;
using BenchmarkClock = chrono::steady_clock;

constexpr size_t RUN_COUNT = 1;
constexpr int DISTANCE_CUTOFF = 30;

enum Stage
{
    LOAD_QUERY,
    PREPARE_OUTPUT,
    LOAD_TEMPLATE,
    DETECT_QUERY,
    COMPUTE_QUERY,
    DETECT_TEMPLATE,
    COMPUTE_TEMPLATE,
    MATCH_BF,
    DISTANCE_FILTER,
    DRAW_RESULT,
    TOTAL,
    STAGE_COUNT
};

struct StageInfo
{
    string name;
    string image;
};

struct Statistics
{
    double mean;
    double median;
    double minimum;
    double maximum;
    double stddev;
};

Statistics summarize(array<double, RUN_COUNT> samples)
{
    const double mean = accumulate(samples.begin(), samples.end(), 0.0) / RUN_COUNT;
    double squaredDeviations = 0.0;
    for (double sample : samples)
        squaredDeviations += (sample - mean) * (sample - mean);

    sort(samples.begin(), samples.end());
    const double median = RUN_COUNT % 2 == 0
        ? (samples[RUN_COUNT / 2 - 1] + samples[RUN_COUNT / 2]) / 2.0
        : samples[RUN_COUNT / 2];
    const double stddev = RUN_COUNT > 1
        ? sqrt(squaredDeviations / (RUN_COUNT - 1))
        : 0.0;
    return {mean,
            median,
            samples.front(), samples.back(),
            stddev};
}

string csvField(const string &value)
{
    string escaped = "\"";
    for (char character : value)
    {
        if (character == '"')
            escaped += '"';
        escaped += character;
    }
    return escaped + '"';
}

int main(int argc, char **argv)
try
{
    if (argc == 2 && string(argv[1]) == "--help")
    {
        cout << "Usage: " << argv[0] << " [QUERY_IMAGE [TEMPLATE_IMAGE]]\n"
             << "Runs 1 iteration with one template. Run from the repository root.\n"
             << "Results are written to sw/test_data/zedboard_timings.csv.\n";
        return 0;
    }
    if (argc > 3)
        throw runtime_error("Expected [QUERY_IMAGE [TEMPLATE_IMAGE]]; use --help for usage.");

    const string queryPath = argc > 1 ? argv[1] : "assets/Nordjyland.png";
    const string templatePath = argc > 2 ? argv[2] : "assets/templates/gamle assets/Egholm.png";
    const string timingPath = "sw/test_data/zedboard_timings.csv";

    ofstream timingFile(timingPath);
    if (!timingFile)
        throw runtime_error("Could not create timing file. Run from the repository root and create sw/test_data/ first.");

    const array<StageInfo, STAGE_COUNT> stages{{
        {"load_image", queryPath},
        {"prepare_output", queryPath},
        {"load_image", templatePath},
        {"detect_keypoints", queryPath},
        {"compute_descriptors", queryPath},
        {"detect_keypoints", templatePath},
        {"compute_descriptors", templatePath},
        {"match_bf", templatePath},
        {"distance_filter", templatePath},
        {"draw_result", templatePath},
        {"total", "pipeline"}
    }};
    array<array<double, RUN_COUNT>, STAGE_COUNT> timings{};
    array<array<size_t, RUN_COUNT>, STAGE_COUNT> counts{};

    const auto detector = ORB::create(30000);
    const auto extractor = ORB::create();
    const auto matcher = BFMatcher::create(NORM_HAMMING, false);

    cout << "OpenCV " << CV_VERSION << ", threads: " << getNumThreads() << '\n'
         << "Query: " << queryPath << "\nTemplate: " << templatePath << '\n'
         << "Running " << RUN_COUNT << " measured iteration (no warm-up).\n";

    for (size_t run = 0; run < RUN_COUNT; ++run)
    {
        const auto totalStart = BenchmarkClock::now();
        auto measure = [&](Stage stage, auto &&action)
        {
            const auto start = BenchmarkClock::now();
            const size_t count = action();
            const auto end = BenchmarkClock::now();
            timings[stage][run] = chrono::duration<double, milli>(end - start).count();
            counts[stage][run] = count;
        };

        Mat queryImage, templateImage, output;
        measure(LOAD_QUERY, [&]
        {
            queryImage = imread(queryPath, IMREAD_GRAYSCALE);
            if (queryImage.empty())
                throw runtime_error("Could not load query image: " + queryPath);
            return queryImage.total();
        });
        measure(PREPARE_OUTPUT, [&]
        {
            cvtColor(queryImage, output, COLOR_GRAY2BGR);
            return output.total();
        });
        measure(LOAD_TEMPLATE, [&]
        {
            templateImage = imread(templatePath, IMREAD_GRAYSCALE);
            if (templateImage.empty())
                throw runtime_error("Could not load template image: " + templatePath);
            return templateImage.total();
        });

        vector<KeyPoint> queryKeypoints, templateKeypoints;
        Mat queryDescriptors, templateDescriptors;
        measure(DETECT_QUERY, [&]
        {
            detector->detect(queryImage, queryKeypoints);
            return queryKeypoints.size();
        });
        measure(COMPUTE_QUERY, [&]
        {
            extractor->compute(queryImage, queryKeypoints, queryDescriptors);
            if (queryDescriptors.empty())
                throw runtime_error("Query image has no ORB descriptors.");
            return queryDescriptors.rows;
        });
        measure(DETECT_TEMPLATE, [&]
        {
            detector->detect(templateImage, templateKeypoints);
            return templateKeypoints.size();
        });
        measure(COMPUTE_TEMPLATE, [&]
        {
            extractor->compute(templateImage, templateKeypoints, templateDescriptors);
            if (templateDescriptors.empty())
                throw runtime_error("Template image has no ORB descriptors.");
            return templateDescriptors.rows;
        });

        vector<DMatch> matches, goodMatches;
        measure(MATCH_BF, [&]
        {
            matcher->match(queryDescriptors, templateDescriptors, matches);
            return matches.size();
        });
        measure(DISTANCE_FILTER, [&]
        {
            for (const DMatch &match : matches)
                if (match.distance <= DISTANCE_CUTOFF)
                    goodMatches.push_back(match);
            return goodMatches.size();
        });

        vector<Point2f> coordinates;
        measure(DRAW_RESULT, [&]
        {
            for (const DMatch &match : goodMatches)
                coordinates.push_back(queryKeypoints[match.queryIdx].pt);
            if (!coordinates.empty())
                rectangle(output, boundingRect(coordinates), Scalar(0, 255, 0), 2);
            return coordinates.size();
        });
        const auto totalEnd = BenchmarkClock::now();
        timings[TOTAL][run] = chrono::duration<double, milli>(totalEnd - totalStart).count();
        counts[TOTAL][run] = 1;

        cout << "Completed " << run + 1 << '/' << RUN_COUNT
             << " iterations. Last pipeline time: " << timings[TOTAL][run] << " ms" << endl;
    }

    timingFile << "iteration,stage,image,milliseconds,count\n" << fixed << setprecision(6);
    for (size_t run = 0; run < RUN_COUNT; ++run)
        for (size_t stage = 0; stage < STAGE_COUNT; ++stage)
            timingFile << run + 1 << ',' << csvField(stages[stage].name) << ','
                       << csvField(stages[stage].image) << ',' << timings[stage][run]
                       << ',' << counts[stage][run] << '\n';

    cout << fixed << setprecision(3) << "\nStage statistics (milliseconds):\n";
    for (size_t stage = 0; stage < STAGE_COUNT; ++stage)
    {
        const Statistics statistics = summarize(timings[stage]);
        cout << stages[stage].name << " [" << stages[stage].image << "]: mean=" << statistics.mean
             << ", median=" << statistics.median << ", min=" << statistics.minimum
             << ", max=" << statistics.maximum << ", stddev=" << statistics.stddev << '\n';
    }

    timingFile.close();
    if (!timingFile)
        throw runtime_error("Could not finish writing timing file.");
    cout << "\nSaved " << timingPath << endl;
    return 0;
}
catch (const exception &error)
{
    cerr << "Benchmark failed: " << error.what() << '\n';
    return 1;
}
