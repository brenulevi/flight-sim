#include "application.h"

#include <GLFW/glfw3.h>

#include <cstdlib>
#include <exception>
#include <iostream>
#include <string_view>

int main(int argc, char* argv[])
{
    int exitCode = EXIT_SUCCESS;
    try {
        Application application;
        application.run(argc > 1 && std::string_view(argv[1]) == "--sandbox");
    } catch (const std::exception& error) {
        std::cerr << "MineFlight: " << error.what() << '\n';
        exitCode = EXIT_FAILURE;
    }

    glfwTerminate();
    return exitCode;
}
