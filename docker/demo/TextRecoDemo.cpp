// CPU text spotting with the authors' TextSpotting class (DB_IC15_resnet18 + CRNN,
// OpenCV dnn) followed by their PlaceRecognition matcher against the GMap room names.
// Usage: TextRecoDemo <textspotting.config> <image> [<image> ...]
#include <chrono>
#include <iostream>
#include "TextSpotting.h"
#include "PlaceRecognition.h"

int main(int argc, char** argv)
{
    if (argc < 3) { std::cerr << "usage: TextRecoDemo <textspotting.config> <image>..." << std::endl; return 2; }
    TextSpotting ts(argv[1]);
    std::vector<std::string> dict;
    dict.push_back("NotValid");
    for (int i = 1; i <= 12; ++i) dict.push_back("Room " + std::to_string(i));
    PlaceRecognition pr(dict);
    int total = 0;
    for (int a = 2; a < argc; ++a)
    {
        cv::Mat img = cv::imread(argv[a]);
        if (img.empty()) { std::cerr << "cannot read " << argv[a] << std::endl; return 1; }
        cv::resize(img, img, cv::Size(640, 480));
        auto t0 = std::chrono::steady_clock::now();
        std::vector<std::string> texts = ts.Infer(img);
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "[textspot] " << argv[a] << ": " << texts.size() << " words in " << ms << " ms:";
        for (auto& t : texts) std::cout << " '" << t << "'";
        std::cout << std::endl;
        std::vector<int> m = pr.Match(texts);
        std::cout << "[textspot]   place matches:";
        for (int id : m) std::cout << " '" << dict[id] << "'";
        std::cout << std::endl;
        total += texts.size();
    }
    std::cout << "[textspot] total words " << total << std::endl;
    return total > 0 ? 0 : 1;
}
