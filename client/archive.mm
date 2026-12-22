#include "pilot.hpp"
#include "draw.hpp"
#include <chrono>
namespace pg::art {
using namespace ui;
void DriveShelf::read(const fs::path& data){
    for(int i=0;i<library::slots;i++){
        entries[i]=library::describe(library::file(data,i));
        backup[i]=library::describe(library::file(data,i,true));
    }
}
void DriveTransfer::perform(){
    try{
        switch(action){
        case FileAction::Save:
            ok=library::store(*snapshot,label,data,slot);break;
        case FileAction::Table:
            ok=snapshot->writeCSV(path,&progress);break;
        case FileAction::Graph:
            ok=snapshot->writeChannels(path,group,first,last,&progress,comparison.get(),offset);break;
        case FileAction::Compare:
        case FileAction::Watch:
        case FileAction::Race:
        case FileAction::Resume:
            // Isolate both solver and state. A cancelled or damaged load
            // cannot change the car, settings, records or current buffer.
            result=std::make_unique<Game>();
            ok=result->loadSlot(path,&progress);
            if(ok&&action!=FileAction::Resume)ok=result->run.size()>=2;
            if(ok&&action==FileAction::Watch){
                result->review(true);result->seek(0);
            }
            if(ok&&action==FileAction::Compare){
                auto other=std::make_shared<Recording>(std::move(result->run));
                result->run=std::move(*snapshot);
                library::Slot current;current.status=library::Slot::Recorded;current.info.label=label;
                result->restore(current);
                const int start=result->run.firstDrive();
                result->match={other,other->firstDrive()-start-result->run.offset(),false};
                result->review(true);result->seek(start);result->playing=false;
            }
            if(ok&&action==FileAction::Race){
                auto base=std::make_shared<Recording>(std::move(result->run));
                result->race(std::move(base),result->loc);
            }
            break;
        }
    }catch(const std::exception&){ok=false;}
    done.store(true,std::memory_order_release);ended.set_value();
}
bool Pilot::canStore()const{
    return !game.data.empty()&&!game.blind()&&!experiment.watching()&&!shelf.watching()&&game.run.size()>0&&
        (screen==Screen::Drive||screen==Screen::Replay||screen==Screen::Pause||screen==Screen::Result||
         screen==Screen::Inspect||(screen==Screen::Library&&origin!=Screen::Home));
}
bool Pilot::canCompare()const{
    return canStore()&&game.run.size()>=2&&game.mode==Mode::Free;
}
void Pilot::openDrives(){
    if(screen==Screen::Library){back();return;}
    if(screen!=Screen::Drive&&screen!=Screen::Home&&screen!=Screen::Pause&&screen!=Screen::Result)return;
    if(game.blind()){notify("Reveal A and B before opening saved drives");return;}
    if(screen==Screen::Drive)enter(Screen::Pause);
    if(game.data.empty()){notify("No local folder is available");return;}
    origin=screen;shelf.from=cursor;
    if(canStore())shelf.current=game.run.preview(game.label());
    shelf.read(game.data);shelf.previous=false;
    int index=0;
    for(int k=0;k<library::slots;k++)
        if(shelf.entries[k].good()&&(!shelf.entries[index].good()||
            shelf.entries[k].info.date>shelf.entries[index].info.date))index=k;
    noticeLeft=0.;
    enter(Screen::Library,index);
}
void Pilot::libraryKey(Key k){
    auto& a=shelf;
    if(a.busy()){
        if(k==Key::Back&&a.job->exportFile())a.job->progress.cancel=true;
        return;
    }
    if(k==Key::Back||k==Key::Library){back();return;}
    if(a.replace>=0){
        if(k==Key::Accept){
            int slot=a.replace;a.replace=-1;
            transfer(FileAction::Save,slot);
        }
        return;
    }
    auto& entry=a.entry(cursor);
    if(k==Key::Up||k==Key::Down){cursor=wrapI(cursor+(k==Key::Down?1:-1),rowCount());noticeLeft=0.;return;}
    if(k==Key::Left||k==Key::Right||k==Key::PaintPlus||k==Key::PaintMinus||k==Key::Strip){
        a.previous=!a.previous;noticeLeft=0.;return;
    }
    if(k==Key::FileLocation||k==Key::Service){openFolder=true;return;}
    if(k==Key::Save||(k==Key::Accept&&!entry.present())){
        if(a.previous){notify("Switch to Current to save a drive");return;}
        if(!canStore()){notify("Drive first, then open Saved drives from Pause");return;}
        if(entry.present()){a.replace=cursor;hits.clear();noticeLeft=0.;return;}
        transfer(FileAction::Save,cursor);return;
    }
    if(k==Key::Accept||k==Key::Load||k==Key::Ghost||k==Key::Telemetry){
        if(!entry.good()){notify(entry.present()?"Unreadable drive. Try Previous.":"This slot is empty");return;}
        if(k==Key::Telemetry&&!canCompare()){notify("Record a free drive to make a comparison");return;}
        transfer(k==Key::Load?FileAction::Resume:k==Key::Ghost?FileAction::Race:
                 k==Key::Telemetry?FileAction::Compare:FileAction::Watch,cursor);
    }
}
void Pilot::transfer(FileAction action,int slot){
    if(shelf.busy()){
        // If Load immediately follows Quick save, the requested
        // recording is the one still being written. Never open its
        // predecessor, including when a write fails.
        if(action==FileAction::Resume&&screen!=Screen::Library&&slot==0&&
           shelf.job->action==FileAction::Save&&shelf.job->slot==0){
            if(screen==Screen::Drive)enter(Screen::Pause);
            shelf.resumeAfterSave=true;hits.clear();lastMenu=-1;return;
        }
        notify("Another file is in progress");return;
    }
    if(game.data.empty()){notify("No local folder is available");return;}
    if(action==FileAction::Resume&&screen!=Screen::Library&&!game.hasSave()){
        notify("No quick save. Open Saved drives to see the other slots.");return;
    }
    if(action==FileAction::Save&&!canStore()){notify("Drive first to create a recording");return;}
    auto job=std::make_shared<DriveTransfer>();
    job->action=action;job->slot=slot;job->data=game.data;
    job->previous=screen==Screen::Library&&shelf.previous;
    if(job->opening()){
        if(screen==Screen::Drive)enter(Screen::Pause);
        if(screen==Screen::Library)shelf.selection=cursor;
        if(action==FileAction::Compare){
            // Preserve a free drive while viewing it alongside another.
            job->label=game.label();job->snapshot=std::make_shared<Recording>(game.run);
        }
        // Hold the original game until both verification passes finish.
        job->path=library::file(game.data,slot,job->previous);
        noticeLeft=0.;lastMenu=-1;hits.clear();
    }else{
        job->snapshot=game.run.fileSnapshot();
        if(action==FileAction::Save)job->label=game.label();
        else{
            std::error_code e;
            auto dir=game.data/(action==FileAction::Graph?"Graphs":"Telemetry");
            fs::create_directories(dir,e);
            if(e){notify("Could not create the export folder");return;}
            auto tm=std::chrono::system_clock::now().time_since_epoch();
            long long stamp=std::chrono::duration_cast<std::chrono::milliseconds>(tm).count();
            const char* name=action==FileAction::Graph?telemetry::scales[plot.group].key:"drive";
            do{job->path=dir/fmt("%s-%lld.csv",name,stamp++);}while(fs::exists(job->path,e)&&!e);
            if(e){notify("Could not create an export");return;}
            if(action==FileAction::Graph){
                job->first=plot.from;job->last=plot.to;job->group=plot.group;
                job->comparison=game.match.drive;job->offset=game.savedTick(0);
            }
        }
    }
    shelf.job=job;
    if(!asynchronous){job->perform();updateTransfer();return;}
    NSThread* worker=[[NSThread alloc]initWithBlock:^{@autoreleasepool{job->perform();}}];
    worker.name=@"Saved drive";
    worker.stackSize=8*1024*1024;
    worker.qualityOfService=job->opening()?NSQualityOfServiceUserInitiated:NSQualityOfServiceUtility;
    [worker start];
}
void Pilot::stopWatching(){
    if(!shelf.parked)return;
    game=std::move(*shelf.parked);shelf.parked.reset();
    hideHUD=shelf.keepHUD;
    resetFrame();
    if(album.watching){album.resume(*this);return;}
    enter(Screen::Library,shelf.selection);noticeLeft=0.;
}
void Pilot::finishTransfer(){
    if(screen==Screen::Drive)album.book.finish(game);
    album.finish();
    experiment.finish();
    if(auto job=shelf.job){
        // A read can be abandoned. A requested save gets to finish its
        // atomic rename before the application terminates.
        if(job->opening()||job->exportFile())job->progress.cancel=true;
        job->ended.get_future().wait();
        shelf.job.reset();shelf.resumeAfterSave=false;
    }
}
void Pilot::updateTransfer(){
    auto work=shelf.job;
    if(!work||!work->done.load(std::memory_order_acquire))return;
    const bool resume=shelf.resumeAfterSave;
    shelf.job.reset();shelf.resumeAfterSave=false;lastMenu=-1;hits.clear();
    if(work->progress.cancel.load()&&!work->ok){notify(work->opening()?"Opening cancelled":"Export cancelled");return;}
    if(work->opening()&&work->progress.cancel.load()){notify("Opening cancelled");return;}
    if(!work->ok){
        if(work->opening()){
            if(screen==Screen::Library){
                auto& slot=(work->previous?shelf.backup:shelf.entries)[work->slot];
                if(slot.steps>=2)slot.status=library::Slot::Unreadable;
            }
            notify(work->previous?"Could not verify this drive. Try Current.":
                   "Could not verify this drive. Try Previous in Saved drives.",4.);
        }
        else notify(work->exportFile()?"Export failed. Check free disk space.":"Could not save this drive");
        return;
    }
    if(work->action==FileAction::Save){
        hasDrive=true;
        if(resume){transfer(FileAction::Resume);return;}
        if(screen==Screen::Library){shelf.previous=false;shelf.read(game.data);cursor=work->slot;}
        notify(!work->slot?"Quick save complete":fmt("Saved drive %02d",work->slot));
        return;
    }
    if(work->exportFile()){
        notify("Saved to "+work->path.parent_path().filename().string()+" / "+work->path.filename().string(),3.);
        return;
    }
    auto& loaded=*work->result;
    if(loaded.car.spec.road.track.enabled)loaded.setup=game.setup;
    bool watch=work->action==FileAction::Watch,compare=work->action==FileAction::Compare;
    if(watch||compare){
        shelf.keepHUD=hideHUD;hideHUD=false;
        if(compare){loaded.flags=game.flags;loaded.setup=game.setup;}
        loaded.data=game.data;loaded.response=game.response;loaded.ghostOn=true;
        shelf.parked=std::make_unique<Game>(std::move(game));
        game=std::move(loaded);resetFrame();enter(Screen::Replay);
        if(compare){plot.group=telemetry::Load;plot.open=true;plot.solo=0;}
        noticeLeft=0.;return;
    }
    auto race=work->action==FileAction::Race;
    loaded.data=game.data;loaded.response=game.response;loaded.inheritRecords(game);
    if(race)loaded.flags=game.flags&~Controls::buttons;
    loaded.ghostOn=race||config.ghost;
    game=std::move(loaded);station=stationIndex(game.loc);flying=game.flying;
    album.enteredDrive(*this);
    changed=false;hideHUD=false;resetFrame();enter(Screen::Drive);
    noticeLeft=game.noticeTime;
}
} // namespace pg::art
