#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <glm/geometric.hpp>
#include "ui/ui_canvas.h"

namespace
{
    void require(bool value,const char* message) { if (!value) throw std::runtime_error(message); }
    template<typename F> void rejected(F&& f,const char* message)
    {
        try { f(); } catch (const std::invalid_argument&) { return; }
        throw std::runtime_error(message);
    }
    void geometryAndText()
    {
        OrthographicCamera camera(0,200,100,0);
        require(glm::length(glm::vec3(camera.projection()*glm::vec4{0,0,0,1})-glm::vec3{-1,1,0})<0.0001f,
                "Orthographic camera lost the top-left origin");
        require(glm::length(glm::vec3(camera.projection()*glm::vec4{200,100,0,1})-glm::vec3{1,-1,0})<0.0001f,
                "Orthographic camera lost the bottom-right bounds");
        rejected([&]{camera.setBounds(0,0,1,0);},"Degenerate orthographic bounds were accepted");
        UiCanvas canvas;
        canvas.clear({200,100});
        canvas.rectangle({10,20},{30,40},{1,0,0,1});
        require(canvas.vertices().size()==6,"UI rectangle did not produce two triangles");
        require(canvas.vertices()[0].position==glm::vec2{10,20} && canvas.vertices()[2].position==glm::vec2{40,60},
                "UI rectangle changed logical coordinates");
        canvas.line({0,0},{10,0},2,{1,1,1,1});
        require(canvas.vertices().size()==12,"UI line geometry is missing");
        canvas.line({0,0},{0,0},2,{1,1,1,1});
        require(canvas.vertices().size()==12,"Zero-length UI stroke produced invalid geometry");
        canvas.circle({50,50},10,1,{1,1,1,1},8);
        require(canvas.vertices().size()==60,"UI circle lost its configured segments");
        const BitmapFont font;
        require(font.glyph('a')==font.glyph('A'),"Builtin font lost lowercase fallback");
        require(font.measure("ABC",2)==glm::vec2{34,14},"Text scaling or spacing is incorrect");
        require(font.measure("A\nBC")==glm::vec2{11,15},"Multiline text measurement is incorrect");
        canvas.clear({200,100});
        canvas.text({4,5},"A\nB",2,{1,1,1,1});
        require(!canvas.vertices().empty(),"Text did not generate drawable glyphs");
        for (const auto& vertex : canvas.vertices())
            require(vertex.position.x>=4 && vertex.position.x<=14 && vertex.position.y>=5 && vertex.position.y<=35,
                    "Text escaped its measured logical bounds");
        rejected([&]{canvas.setSize({1,-1});},"Negative UI canvas size was accepted");
        rejected([&]{canvas.text({0,0},"A",0,{1,1,1,1});},"Zero text scale was accepted");
        canvas.clear({320,240});
        require(canvas.vertices().empty() && canvas.size()==glm::vec2{320,240},"UI frame reset retained old geometry");
    }

    void controls()
    {
        const UiRect bounds{{10,20},{30,40}};
        require(bounds.contains({10,20}) && !bounds.contains({40,60}), "UI hit-testing lost its half-open bounds");
        UiClick<int> click;
        click.press(1);
        require(!click.release(2) && !click.release(1), "Releasing over another control retained the original press");
        click.press(1);
        require(click.release(1) && !click.release(1), "A click on one control must activate exactly once");
        click.press(1);
        click.cancel();
        require(!click.release(1), "A canceled press activated its control");

        UiCanvas canvas;
        canvas.framedRectangle(bounds, {1,0,0,1}, {0,1,0,1});
        require(canvas.vertices().size() == 12 && canvas.vertices()[6].position == glm::vec2{11,21} &&
                canvas.vertices()[6].color == glm::vec4{0,1,0,1}, "A framed rectangle lost its inset fill");
    }
}
int main()
{
    try { geometryAndText(); controls(); std::cout<<"Orthographic projection, UI shapes, text layout, and controls passed\n"; return EXIT_SUCCESS; }
    catch(const std::exception& error) { std::cerr<<error.what()<<'\n'; return EXIT_FAILURE; }
}
