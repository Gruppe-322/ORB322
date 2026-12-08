#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <opencv2/opencv.hpp>

#include <filesystem>
#include <fstream>
#include <iterator>

using namespace cv;
using namespace std;

const int DISTANCE_CUTOFF = 30;

Ptr<FeatureDetector> detector = ORB::create(50000);
Ptr<DescriptorExtractor> extractor = ORB::create();
Ptr<BFMatcher> matcher = BFMatcher::create(NORM_HAMMING, true);

Mat load_unicode_grayscale(const wchar_t *path)
{
    ifstream file(filesystem::path(path), ios::binary);
    if (!file)
        return {};

    vector<uchar> bytes((istreambuf_iterator<char>(file)),
                        istreambuf_iterator<char>());
    return imdecode(bytes, IMREAD_GRAYSCALE);
}

const map<string, Mat> templates = {
    {"Aalborg.png", load_unicode_grayscale(L"assets/templates/gamle assets/Aalborg.png")},
    {"Egholm.png", load_unicode_grayscale(L"assets/templates/gamle assets/Egholm.png")},
    {"frederikshavn.png", load_unicode_grayscale(L"assets/templates/frederikshavn.png")},
    {"Kridt.png", load_unicode_grayscale(L"assets/templates/gamle assets/Kridt.png")},
    {"ThatPlaceYouKnow.png", load_unicode_grayscale(L"assets/templates/gamle assets/ThatPlaceYouKnow.png")},
    {"borreholm.png", load_unicode_grayscale(L"assets/templates/borreholm.png")},
    {"dory.png", load_unicode_grayscale(L"assets/templates/dory.png")},
    {"hals.png", load_unicode_grayscale(L"assets/templates/hals.png")},
    {"kridtgrav.png", load_unicode_grayscale(L"assets/templates/kridtgrav.png")},
    {"livø.png", load_unicode_grayscale(L"assets/templates/liv\u00F8.png")},
    {"lundø.png", load_unicode_grayscale(L"assets/templates/lund\u00F8.png")},
    {"testcenter.png", load_unicode_grayscale(L"assets/templates/testcenter.png")},
    {"random.png", load_unicode_grayscale(L"assets/templates/random.png")},
    {"sort.png", load_unicode_grayscale(L"assets/templates/Mariager Fjord.png")}};

tuple<vector<KeyPoint>, Mat> KeyPoint_descriptors(const Mat &image)
{
    vector<KeyPoint> image_keypoints;
    detector->detect(image, image_keypoints);

    Mat image_descriptors;
    extractor->compute(image, image_keypoints, image_descriptors);

    return make_tuple(move(image_keypoints), move(image_descriptors));
};

int main()
try
{
    Mat sateliteImage = imread("assets/Nordjyland.png", IMREAD_GRAYSCALE);
    if (sateliteImage.empty())
    {
        cerr << "Could not load Nordjyland.png. Run from the directory containing ourorb/." << endl;
        return 1;
    }

    if (!sateliteImage.isContinuous())
    {
        sateliteImage = sateliteImage.clone();
    }

    Mat output;
    cvtColor(sateliteImage, output, COLOR_GRAY2BGR);

    for (const auto &entry : templates)
    {
        const Mat &temp = entry.second;
        if (temp.empty())
        {
            cerr << "Template image not found: " << entry.first << endl;
            return 1;
        }
    }

    vector<KeyPoint> image_keypoints;
    Mat image_descriptors;
    tie(image_keypoints, image_descriptors) = KeyPoint_descriptors(sateliteImage);

    if (image_descriptors.rows < 2)
    {
        cerr << "Not enough ORB descriptors in satellite image\n";
        return 1;
    }

    cout << "Satellite ORB descriptors: " << image_descriptors.rows << endl;

    for (const auto &entry : templates)
    {
        const Mat &temp = entry.second;
        vector<KeyPoint> temp_keypoints;
        Mat temp_descriptors;
        tie(temp_keypoints, temp_descriptors) = KeyPoint_descriptors(temp);

        if (temp_descriptors.rows < 2)
        {
            cerr << "Not enough ORB descriptors in template: " << entry.first << endl;
            continue;
        }

        vector<DMatch> better_matches;
        matcher->match(image_descriptors, temp_descriptors, better_matches);

        vector<Point2f> cords;
        for (const DMatch &match : better_matches)
        {
            if (match.distance <= DISTANCE_CUTOFF)
            {
                cords.push_back(image_keypoints[match.queryIdx].pt);
                // if (entry.first == "Egholm.png")
                // {
                    // cout << entry.first << ' '
                        //  << image_keypoints[match.queryIdx].pt.x << ' '
                        //  << image_keypoints[match.queryIdx].pt.y << ' '
                        //  << match.distance << endl;
                // }
            }
        }

        if (!cords.empty())
        {
            Point2f center(0.0f, 0.0f);
            for (const Point2f &point : cords)
                center += point;
            center *= 1.0f / static_cast<float>(cords.size());

            double mean_distance = 0.0;
            for (const Point2f &point : cords)
                mean_distance += norm(point - center);
            mean_distance /= cords.size();

            double pooled_variance = 0.0;
            for (const Point2f &point : cords)
            {
                const Point2f deviation = point - center;
                pooled_variance += deviation.x * deviation.x + deviation.y * deviation.y;
            }
            if (cords.size() > 1)
                pooled_variance /= 2.0 * (cords.size() - 1);
            const double distance_limit = mean_distance + 2.0 * sqrt(pooled_variance);

            vector<Point2f> inlier_points;
            for (const Point2f &point : cords)
            {
                if (norm(point - center) <= distance_limit)
                {
                    inlier_points.push_back(point);
                    circle(output, Point(cvRound(point.x), cvRound(point.y)), 4, Scalar(0, 255, 0), 2);
                }
            }
            circle(output, center, 10, Scalar(255, 0, 0), 2);
            rectangle(output, boundingRect(inlier_points), Scalar(0, 0, 255), 2);
        }
    }

    if (!imwrite("output.png", output))
    {
        cerr << "Could not write output.png" << endl;
        return 1;
    }

    return 0;
}
catch (const std::exception &error)
{
    cerr << "ORB failed: " << error.what() << '\n';
    return 1;
}