#pragma once
#include "draw.hpp"
namespace pg::art::ui {
template<class Book,class Goal,class Format>
void medalCard(double x,double y,double w,int i,const Book& book,Goal goal,Format metric){
    constexpr RGB coal=0x10181e,ranks[]={0xabc1cb,0xf5a567,0xc0d5df,0xffd06a};
    auto& record=book.best[i];
    int medal=record.medals(i);
    rect(x,y,w,275,coal,.93,9);border(x,y,w,275,white,.115,9);
    text("PERSONAL BEST",x+19,y+26,12.3,0x98afb9,Bold,0,1.3);
    text(fmt("%d / 15 medals",book.medals()),x+w-19,y+26,15,ice,Digits,1);
    if(record.seconds){
        text(metric(i,record.value,false),x+18,y+68,25,white,Bold,0,-.55,1,w-171);
        text(series::rank(medal),x+w-19,y+68,18,ranks[medal],Bold,1);
    }else text("Set your first score",x+18,y+67,23,white,Bold,0,-.45);
    rect(x+18,y+102,w-36,1,white,.14);
    for(int k=0;k<3;k++){
        double t=y+135+48*k;
        circle(x+28,t,7.3,ranks[k+1],medal>=k+1?1.:.28);
        if(medal<k+1)circle(x+28,t,5.,coal);
        text(series::rank(k+1),x+50,t,17,ranks[k+1],Bold);
        double value=std::array{goal.bronze,goal.silver,goal.gold}[k];
        text(metric(i,value,true),x+w-19,t,17,white,Digits,1,0,1,w-144);
    }
}
}
