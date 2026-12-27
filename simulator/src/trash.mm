#include "trash.h"

#import <Foundation/Foundation.h>

bool moveToTrash(const std::filesystem::path& path, std::string& error) {
    @autoreleasepool {
        NSURL* const url = [NSURL fileURLWithPath:@(path.c_str())];
        NSError* failed = nil;
        if ([NSFileManager.defaultManager trashItemAtURL:url resultingItemURL:nil error:&failed]) return true;
        error = failed.localizedDescription.UTF8String;
        return false;
    }
}
