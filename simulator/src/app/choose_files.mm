#include "choose_files.h"

#import <AppKit/AppKit.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>

#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

void askForStlFiles(GLFWwindow* window, std::vector<std::filesystem::path>& chosen) {
    NSWindow* const parent = glfwGetCocoaWindow(window);
    if (parent.attachedSheet) return;
    NSOpenPanel* const panel = [NSOpenPanel openPanel];
    panel.allowsMultipleSelection = YES;
    panel.canChooseDirectories = NO;
    panel.message = @"Pick STL files to add to the scene";
    panel.prompt = @"Add";
    UTType* const stl = [UTType typeWithFilenameExtension:@"stl"];
    if (stl) panel.allowedContentTypes = @[ stl ];
    std::vector<std::filesystem::path>* const list = &chosen;
    [panel beginSheetModalForWindow:parent
                  completionHandler:^(NSModalResponse response) {
                    if (response != NSModalResponseOK) return;
                    for (NSURL* url in panel.URLs) list->push_back(url.fileSystemRepresentation);
                  }];
}
