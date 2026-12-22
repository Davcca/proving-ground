#pragma once
#include "game.hpp"
#include <memory>
#include <future>

namespace pg::art {
class Pilot;
enum class FileAction { Save, Watch, Resume, Race, Compare, Table, Graph };

struct DriveTransfer {
    FileAction action=FileAction::Watch;
    int slot=0;
    library::Label label{};
    bool previous=false;
    fs::path data,path;
    telemetry::Group group=telemetry::Load;
    int first=0,last=0;
    library::Progress progress;
    std::shared_ptr<Recording> snapshot;
    std::shared_ptr<const Recording> comparison;
    int offset=0;
    std::unique_ptr<Game> result;
    std::atomic<bool> done=false;
    std::promise<void> ended;
    bool ok=false;
    bool exportFile()const{return action==FileAction::Table||action==FileAction::Graph;}
    bool opening()const{return action!=FileAction::Save&&!exportFile();}
    void perform();
};
struct DriveShelf {
    std::array<library::Slot,library::slots> entries{},backup{};
    library::Card current{};
    bool previous=false,resumeAfterSave=false;
    int replace=-1,from=0;
    std::unique_ptr<Game> parked;
    int selection=0;
    bool keepHUD=false;
    std::shared_ptr<DriveTransfer> job;
    void read(const fs::path& data);
    void draw(Pilot& p)const;
    void status(Pilot& p)const;
    bool busy()const{return bool(job);}
    bool opening()const{return job&&(resumeAfterSave||job->opening());}
    bool watching()const{return bool(parked);}
    const library::Slot& entry(int index)const{return (previous?backup:entries)[index];}
};
} // namespace pg::art
