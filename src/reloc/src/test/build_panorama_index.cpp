#include "reloc/loc/panorama_index.hpp"

#include <iostream>

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::cerr << "Usage: build_panorama_index DATABASE_DIRECTORY\n";
        return 1;
    }
    if (!reloc::loc::PanoramaIndex::Build(argv[1])) {
        std::cerr << "Failed to build panorama index for " << argv[1] << '\n';
        return 1;
    }
    std::cout << "Saved panorama_index.bin in " << argv[1] << '\n';
    return 0;
}
