#pragma once

#include <filesystem>
#include <glad/gl.h>
#include <unordered_map>
#include <string>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

class Shader
{
public:
    Shader(const char* vertexSource, const char* fragmentSource);
    ~Shader();
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;
    Shader(Shader&& other) noexcept;
    Shader& operator=(Shader&&) = delete;

    // A fragment library is appended after the main shader and shares its GLSL version.
    static Shader fromFiles(const std::filesystem::path& vertexPath, const std::filesystem::path& fragmentPath,
                            const std::filesystem::path& fragmentLibrary = {});

    void use() const;
    bool hasUniform(const std::string& name);

    // Set uniforms after making this program active with use().
    void setInt(const std::string& name, int value);
    void setFloat(const std::string& name, float value);
    void setVec3(const std::string& name, const glm::vec3& value);
    void setMat4(const std::string& name, const glm::mat4& value);

private:
    GLuint compileShader(GLenum type, const char* source) const;
    GLint getUniformLocation(const std::string& name);
    GLint findUniformLocation(const std::string& name);

private:
    GLuint program_;
    std::unordered_map<std::string, GLint> uniforms_;
};
