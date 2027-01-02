#pragma once

#include <map>
#include <memory>
#include <vector>

#include "../../drawing/pad_picture.h"
#include "../../scene.h"

namespace studio {

class DrawnPapers {
public:
    void update(const std::vector<DrawItem>& items);
    unsigned int textureIfAny(const DrawItem& item) const;

private:
    struct Paper {
        unsigned int texture = 0;
        std::shared_ptr<const drawing::PadPicture> picture;
    };

    std::map<int, Paper> papers_;
};

}
