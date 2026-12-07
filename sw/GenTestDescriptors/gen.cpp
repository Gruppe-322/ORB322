#include <fstream>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <opencv2/opencv.hpp>

using namespace cv;
using namespace std;

Ptr<FeatureDetector> detector = ORB::create(50000);
Ptr<DescriptorExtractor> extractor = ORB::create();

const map<string, wstring> templates = {
    {"Aalborg", L"assets/templates/gamle assets/Aalborg.png"},
    {"Egholm", L"assets/templates/gamle assets/Egholm.png"},
    {"Fredrikshavn", L"assets/templates/gamle assets/Fredrikshavn.png"},
    {"Kridt", L"assets/templates/gamle assets/Kridt.png"},
    {"ThatPlaceYouKnow", L"assets/templates/gamle assets/ThatPlaceYouKnow.png"},
    {"borreholm", L"assets/templates/borreholm.png"},
    {"dory", L"assets/templates/dory.png"},
    {"hals", L"assets/templates/hals.png"},
    {"kridtgrav", L"assets/templates/kridtgrav.png"},
    {"livoe", L"assets/templates/liv\u00F8.png"},
    {"lundoe", L"assets/templates/lund\u00F8.png"},
    {"testcenter", L"assets/templates/testcenter.png"},
    {"nordjylland", L"assets/Nordjyland.png"},
    {"mariagerFjord", L"assets/templates/MariagerFjord.png"}
};

Mat load_grayscale(const wstring &path)
{
    ifstream file(filesystem::path(path), ios::binary);
    if (!file)
        return Mat();

    vector<uchar> encoded((istreambuf_iterator<char>(file)), istreambuf_iterator<char>());
    return imdecode(encoded, IMREAD_GRAYSCALE);
}

tuple<vector<KeyPoint>, Mat> KeyPoint_descriptors(const Mat &image)
{
    vector<KeyPoint> image_keypoints;
    detector->detect(image, image_keypoints);

    Mat image_descriptors;
    extractor->compute(image, image_keypoints, image_descriptors);

    return make_tuple(move(image_keypoints), move(image_descriptors));
};

int main()
{
    for (const auto &entry : templates)
    {
        const Mat image = load_grayscale(entry.second);
        if (image.empty())
            throw runtime_error("Could not load template image: " + entry.first);

        vector<KeyPoint> keypoints;
        Mat descriptors;
        tie(keypoints, descriptors) = KeyPoint_descriptors(image);

        if (descriptors.empty() || descriptors.type() != CV_8UC1 || descriptors.cols != 32)
            throw runtime_error("Expected ORB descriptors with 32 bytes per row");

        if (descriptors.rows > 1024)
        {
            cerr << "Excluding " << entry.first << ": " << descriptors.rows
                 << " descriptors (maximum is 1024)\n";
            continue;
        }

        const string path = "data/" + entry.first + ".mem";
        const string descriptors_pt = "data/" + entry.first + "_pt.mem";
        ofstream file(path);
        if (!file)
            throw runtime_error("Could not open " + path + " for writing");

        ofstream file_pt(descriptors_pt);
        if (!file_pt)
            throw runtime_error("Could not open " + descriptors_pt + " for writing");

        for (int row = 0; row < descriptors.rows; ++row)
        {
            for (int col = 0; col < descriptors.cols; ++col)
            {
                const uchar value = descriptors.at<uchar>(row, col);
                for (int bit = 7; bit >= 0; --bit)
                    file << ((value >> bit) & 1);
            }
            file << '\n';
        }

        for (const KeyPoint &keypoint : keypoints)
            file_pt << keypoint.pt.x << ' ' << keypoint.pt.y << '\n';
    }
}
