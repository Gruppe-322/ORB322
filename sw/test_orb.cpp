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

Ptr<FeatureDetector> detector = ORB::create(50000);
Ptr<DescriptorExtractor> extractor = ORB::create();
Ptr<DescriptorMatcher> matcher = BFMatcher::create(NORM_HAMMING);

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
    {"Fredrikshavn.png", load_unicode_grayscale(L"assets/templates/gamle assets/Fredrikshavn.png")},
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
    {"sort.png", load_unicode_grayscale(L"assets/templates/Mariager Fjord.png")}
};

tuple<vector<KeyPoint>, Mat> KeyPoint_descriptors(const Mat &image)
{
    vector<KeyPoint> image_keypoints;
    detector->detect(image, image_keypoints);

    Mat image_descriptors;
    extractor->compute(image, image_keypoints, image_descriptors);

    return make_tuple(move(image_keypoints), move(image_descriptors));
};


int main() try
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



        vector<vector<DMatch>> matches12, matches21;
        matcher->knnMatch(image_descriptors, temp_descriptors, matches12, 2);
        matcher->knnMatch(temp_descriptors, image_descriptors, matches21, 2);

        const float ratio = 0.75f;
        vector<DMatch> good_matches1, good_matches2;

        for (const vector<DMatch> &matches : matches12)
        {
            if (matches.size() >= 2 && matches[0].distance < ratio * matches[1].distance)
                good_matches1.push_back(matches[0]);
        }

        for (const vector<DMatch> &matches : matches21)
        {
            if (matches.size() >= 2 && matches[0].distance < ratio * matches[1].distance)
                good_matches2.push_back(matches[0]);
        }

        vector<DMatch> better_matches;
        for (const DMatch &match1 : good_matches1)
        {
            for (const DMatch &match2 : good_matches2)
            {
                if (match1.queryIdx == match2.trainIdx && match2.queryIdx == match1.trainIdx)
                {
                    better_matches.push_back(DMatch(match1.queryIdx, match1.trainIdx, match1.distance));
                    break;
                }
            }
        }

        vector<Point2f> cords;
        for (const DMatch &match : better_matches)
        {
            cords.push_back(image_keypoints[match.queryIdx].pt);
            if (entry.first == "Egholm.png"){
                cout << entry.first << ' ' << image_keypoints[match.queryIdx].pt.x << ' ' << image_keypoints[match.queryIdx].pt.y << endl; 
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

            double squared_deviation = 0.0;
            for (const Point2f &point : cords)
            {
                const double deviation = norm(point - center) - mean_distance;
                squared_deviation += deviation * deviation;
            }
            const double distance_limit = mean_distance + 2.0 * sqrt(squared_deviation / cords.size());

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