#include <iostream>
#include <kalmancore/kitti/KittiLabelReader.hpp>

int main(){
    std::string path = "data/kitti/label_02/0000.txt";

    const auto summary = kalmancore::kitti::KittiLabelReader::summarizeTracks(path);

    for(const auto& line : summary){
        std::cout << line << std::endl;
    }

    return 0;
}