#include "Entity.hpp"
#include <algorithm>
#include <limits>

namespace artyshock {
namespace {
struct Reader {
    const std::vector<uint8_t>& data;
    size_t pos,end;
    bool word(uint32_t& v) {
        if(end-pos<4)return false;
        v=uint32_t(data[pos]) | uint32_t(data[pos+1])<<8 |
          uint32_t(data[pos+2])<<16 | uint32_t(data[pos+3])<<24;
        pos+=4;
        return true;
    }
    bool count(uint32_t& v,uint32_t limit=4096) {
        return word(v) && v<=limit && v<=end-pos;
    }
    bool name(std::string& str) {
        if(pos>=end)return false;
        size_t n=data[pos++];
        if(n>end-pos)return false;
        str.assign(reinterpret_cast<const char*>(data.data()+pos),n);
        pos+=n;
        return true;
    }
    bool strings(std::vector<std::string>& out) {
        uint32_t countNames;
        if(!count(countNames))return false;
        out.resize(countNames);
        for(auto& text:out)if(!name(text))return false;
        return true;
    }
};
void countBranch(const ParsedParamBranch& node,size_t& nodes,size_t& values) {
    nodes+=1+node.attrs.size();
    for(const auto& item:node.attrs)values+=item.second.size();
    for(const auto& child:node.children)countBranch(child,nodes,values);
}
}

const EntityTemplateHeader::State* EntityTemplateHeader::findState(const std::string& state) const {
    for(const auto& s:states)if(s.name==state)return &s;
    return nullptr;
}

const EntityTemplateHeader* EntityCatalog::find(const std::string& name) const {
    auto it=templates.find(name);
    return it==templates.end()?nullptr:&it->second;
}

bool EntityCatalog::read(const std::vector<uint8_t>& data) {
    EntityCatalog result;
    Reader r{data,0,data.size()};
    uint32_t count;
    if(!r.count(count) || !count)return false;
    for(uint32_t j=0;j<count;++j) {
        EntityTemplateHeader t;
        uint32_t n;
        if(!r.name(t.class_name) || !r.name(t.template_name) ||
           !r.strings(t.property_names) || !r.count(n))return false;
        t.property_flags.resize(n);
        for(auto& flag:t.property_flags)if(!r.word(flag))return false;
        if(!r.count(n) || !n)return false;
        t.records.resize(n);
        for(auto& entry:t.records)
            if(!r.word(entry.first) || !r.word(entry.second))return false;
        if(!r.count(n))return false;
        t.states.resize(n);
        for(auto& state:t.states)
            if(!r.name(state.name) || !r.word(state.first) || !r.word(state.last) ||
               state.first>state.last || state.last>=t.records.size())return false;
        const auto key=t.template_name;
        if(!result.templates.emplace(key,std::move(t)).second)return false;
    }
    if(!r.count(count))return false;
    for(uint32_t j=0;j<count;++j) {
        std::string script;
        uint32_t n;
        if(!r.name(script) || !r.count(n) || result.commands.count(script))return false;
        auto& code=result.commands[script];
        code.resize(n);
        for(auto& command:code) {
            uint32_t argc;
            if(!r.name(command.op) || !r.count(argc,256))return false;
            command.args.resize(argc);
            for(auto& arg:command.args)
                if(!ParamValue::readFromBuffer(data.data(),r.end,r.pos,arg))return false;
        }
    }
    if(!r.strings(result.lanes) || !r.count(count))return false;
    for(uint32_t j=0;j<count;++j) {
        std::string context,lane;
        if(!r.name(context) || !r.name(lane) ||
           std::find(result.lanes.begin(),result.lanes.end(),lane)==result.lanes.end() ||
           !result.contexts.emplace(context,lane).second)return false;
    }
    if(r.pos!=r.end)return false;
    *this=std::move(result);
    return true;
}

bool BinScriptDB::load(const std::vector<uint8_t>& data,size_t begin,size_t end) {
    if(begin>end || end>data.size())return false;
    Reader r{data,begin,end};
    decltype(entries_) result;
    uint32_t count;
    if(!r.count(count))return false;
    for(uint32_t j=0;j<count;++j) {
        uint32_t nodeCount,valueCount,header;
        std::string key,name;
        if(!r.name(key) || !r.word(nodeCount) || !r.word(valueCount) ||
           !r.name(name) || !r.word(header) || !(header&0x10000000u))return false;
        ParsedParamBranch branch;
        if(!parseParamBranchBody(data.data(),end,r.pos,name,header,branch,0))return false;
        size_t nodes=0,values=0;
        countBranch(branch,nodes,values);
        if(nodes!=nodeCount || values!=valueCount || !result.emplace(key,std::move(branch)).second)return false;
    }
    if(r.pos!=end)return false;
    entries_=std::move(result);
    return true;
}

const ParsedParamBranch* BinScriptDB::find(const std::string& key) const {
    auto it=entries_.find(key);
    return it==entries_.end()?nullptr:&it->second;
}

bool EntityMng::activateCtx(const std::string& context) {
    auto found=catalog.contexts.find(context);
    if(found==catalog.contexts.end())return false;
    active_contexts_[found->second]=context;
    return true;
}

std::string EntityMng::getActiveCtx(const std::string& lane) const {
    auto found=active_contexts_.find(lane);
    return found==active_contexts_.end()?std::string():found->second;
}

EntityMng::Handle EntityMng::newEntity(const std::string& model,const std::string& name,
                                      const std::string& context) {
    auto desc=catalog.find(model);
    if(!desc || (!context.empty() && !catalog.contexts.count(context)))return {};
    auto h=create(desc->class_name,name);
    if(!h)return {};
    h->template_name=model;
    h->context=context;
    if(desc->findState("start"))h->state="start";
    return h;
}

bool EntityMng::state(uint32_t id,const std::string& name) {
    auto h=handle(id);
    if(!h)return false;
    auto desc=catalog.find(h->template_name);
    if(!desc || !desc->findState(name))return false;
    h->state=name;
    return true;
}

bool EntityMng::execCmds(const std::string& sequence) {
    auto script=catalog.commands.find(sequence);
    if(script==catalog.commands.end())return false;
    for(const auto& command:script->second) {
        const auto& a=command.args;
        using Tag=ParamValue::Tag;
        if(command.op=="create") {
            if(a.size()!=5 || a[0].tag!=Tag::Name || a[1].tag!=Tag::Name ||
               a[2].tag!=Tag::UInt32 || a[3].tag!=Tag::Name || a[4].tag!=Tag::Name)return false;
            auto context=catalog.contexts.find(a[4].str_val);
            if(context==catalog.contexts.end() || context->second!=a[3].str_val)return false;
            auto h=newEntity(a[0].str_val,a[1].str_val,a[4].str_val);
            if(!h)return false;
            h->enabled=a[2].u32_val!=0;
        } else if(command.op=="activateCtx") {
            if(a.size()!=1 || a.front().tag!=Tag::Name || !activateCtx(a.front().str_val))return false;
        } else return false;
    }
    return true;
}
} // namespace artyshock

