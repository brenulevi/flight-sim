#include "shader.h"

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <glm/gtc/type_ptr.hpp>

namespace
{
    std::string readShaderFile(const std::filesystem::path& path)
    {
        std::ifstream file(path, std::ios::binary);
        if (!file)
        {
            throw std::runtime_error("Could not open shader file: " + path.string());
        }

        std::ostringstream source;
        if (!(source << file.rdbuf()))
        {
            throw std::runtime_error("Could not read shader file: " + path.string());
        }
        return source.str();
    }
}

Shader::Shader(const char *vertexSource, const char *fragmentSource)
{
    const GLuint vertexShader = compileShader(GL_VERTEX_SHADER, vertexSource);
    GLuint fragmentShader;
    try
    {
        fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentSource);
    }
    catch (...)
    {
        glDeleteShader(vertexShader);
        throw;
    }

    program_ = glCreateProgram();
    glAttachShader(program_, vertexShader);
    glAttachShader(program_, fragmentShader);
    glLinkProgram(program_);
    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    GLint success;
    glGetProgramiv(program_, GL_LINK_STATUS, &success);
    if(!success)
    {
        GLint logLength;
        glGetProgramiv(program_, GL_INFO_LOG_LENGTH, &logLength);
        std::string log(logLength, ' ');
        glGetProgramInfoLog(program_, logLength, nullptr, log.data());
        glDeleteProgram(program_);
        throw std::runtime_error("Shader program linking failed: " + log);
    }
}

Shader::~Shader()
{
    glDeleteProgram(program_);
}

Shader::Shader(Shader&& other) noexcept
    : program_(std::exchange(other.program_, 0)), uniforms_(std::move(other.uniforms_))
{
}

bool Shader::hasUniform(const std::string& name)
{
    return findUniformLocation(name) != -1;
}

Shader Shader::fromFiles(const std::filesystem::path& vertexPath, const std::filesystem::path& fragmentPath,
                         const std::filesystem::path& fragmentLibrary)
{
    const std::string vertexSource = readShaderFile(vertexPath);
    std::string fragmentSource = readShaderFile(fragmentPath);
    if (!fragmentLibrary.empty()) fragmentSource += "\n#line 1 1\n" + readShaderFile(fragmentLibrary);
    try
    {
        return Shader(vertexSource.c_str(), fragmentSource.c_str());
    }
    catch (const std::runtime_error& error)
    {
        const auto library = fragmentLibrary.empty() ? std::string{} : " with " + fragmentLibrary.string();
        throw std::runtime_error("Shader files " + vertexPath.string() + " and " + fragmentPath.string() +
                                 library + ": " + error.what());
    }
}

void Shader::use() const
{
    glUseProgram(program_);
}

void Shader::setInt(const std::string& name, int value)
{
    glUniform1i(getUniformLocation(name), value);
}

void Shader::setFloat(const std::string& name, float value)
{
    glUniform1f(getUniformLocation(name), value);
}

void Shader::setVec3(const std::string& name, const glm::vec3& value)
{
    glUniform3fv(getUniformLocation(name), 1, glm::value_ptr(value));
}

void Shader::setMat4(const std::string& name, const glm::mat4& value)
{
    glUniformMatrix4fv(getUniformLocation(name), 1, GL_FALSE, glm::value_ptr(value));
}

GLuint Shader::compileShader(GLenum type, const char *source) const
{
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint success;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if(!success)
    {
        GLint logLength;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &logLength);
        std::string log(logLength, ' ');
        glGetShaderInfoLog(shader, logLength, nullptr, log.data());
        glDeleteShader(shader);
        const char* stage = type == GL_VERTEX_SHADER ? "Vertex" : "Fragment";
        throw std::runtime_error(std::string(stage) + " shader compilation failed: " + log);
    }

    return shader;
}

GLint Shader::getUniformLocation(const std::string &name)
{
    const GLint location = findUniformLocation(name);
    if (location == -1) throw std::runtime_error("Uniform '" + name + "' not found in shader program");
    return location;
}

GLint Shader::findUniformLocation(const std::string &name)
{
    auto it = uniforms_.find(name);
    if(it != uniforms_.end())
    {
        return it->second;
    }

    GLint location = glGetUniformLocation(program_, name.c_str());
    uniforms_[name] = location;
    return location;
}
