#pragma once
#include "crash.hpp"
#include <string>
namespace pg {
enum class SheetView {Floor,LeftDoor,RightDoor,Front,Rear,Top,Dash,Count};
constexpr int sheetCount=int(SheetView::Count);
const char* viewLabel(SheetView);
struct Datum {
    std::string id;
    V at{};
    int member=-1;
    double fraction=0.;
    V seat{};
    V position(const ImpactFrame&)const;
};
Datum attachDatum(std::string id,V at,Zone group);
struct Dimension {
    int a,b;
    double nominal; // published centre-to-centre distance in millimetres
    SheetView view;
    const char* name;
    bool mirror;
};
struct BodyGrid {
    std::vector<Datum> marks;
    std::vector<Dimension> spans;
    BodyGrid();
    double length(int i)const;
    double length(int i,const ImpactFrame&)const;
};
const BodyGrid& bodyGrid();
struct ImpactClip;
struct SurveyRow {
    double start=0.,remaining=0.;
    int peak=0;
    std::vector<double> changes;  // millimetres relative to the first instant
};
struct BodySurvey {
    std::vector<SurveyRow> readings;
    void read(const ImpactClip&);
    int strongest(SheetView)const;
    SheetView largest()const;
};
}
