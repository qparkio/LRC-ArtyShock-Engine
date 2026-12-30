// Compare an independent run to an original executable recording. The game
// sees only the eight input fields. References are opened after shutdown.
#include "engine/DriveTest.hpp"
#include <charconv>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace fs = std::filesystem;
using namespace artyshock;

namespace {
using Fields = std::vector<std::string_view>;
Fields split(std::string_view line) {
    Fields result;
    for (;;) {
        auto sep=line.find(',');
        auto field=line.substr(0,sep);
        if (field.empty()) throw std::runtime_error("empty field");
        result.push_back(field);
        if (sep==line.npos) return result;
        line.remove_prefix(sep+1);
    }
}
float number(std::string_view field) {
    float v=0;
    auto end=field.data()+field.size();
    auto parsed=std::from_chars(field.data(),end,v);
    if (parsed.ec!=std::errc{} || parsed.ptr!=end || !std::isfinite(v))
        throw std::runtime_error("bad value: "+std::string(field));
    return v;
}

int compare(const fs::path& run,const fs::path& reference) {
    std::ifstream a(run),b(reference);
    std::string headerA,headerB;
    if (!std::getline(a,headerA) || !std::getline(b,headerB))
        throw std::runtime_error("cannot read output or reference header");
    const auto columns=split(headerA);
    const auto expected=split(headerB);
    if (expected.size()!=94 || expected[0]!="time" || expected[1]!="shot_ms")
        throw std::runtime_error("expected time, shot_ms and 92 vehicle and camera channels");
    std::vector<size_t> indices;
    for (auto k:expected) {
        auto it=std::find(columns.begin(),columns.end(),k);
        if (it==columns.end() || std::count(columns.begin(),columns.end(),k)!=1 ||
            std::count(expected.begin(),expected.end(),k)!=1)
            throw std::runtime_error("missing or duplicate field: "+std::string(k));
        indices.push_back(it-columns.begin());
    }
    std::string sa,sb;
    size_t frames=0, different=0, rows=0;
    float maximum=0;
    while (std::getline(b,sb)) {
        ++frames;
        if (!std::getline(a,sa)) throw std::runtime_error("early end of output");
        auto data=split(sa),ref=split(sb);
        if (data.size()!=columns.size() || ref.size()!=indices.size())
            throw std::runtime_error("field count mismatch");
        auto prior=different;
        for (size_t j=0;j<indices.size();++j) {
            auto v=number(data[indices[j]]),target=number(ref[j]);
            auto delta=std::abs(v-target);
            if (v==target) continue;
            if (++different<=6)
                std::cerr << "frame " << frames << " t=" << ref[0] << " " << expected[j]
                          << " expected " << ref[j] << " got " << data[indices[j]] << " delta " << delta << "\n";
            maximum=std::max(maximum,delta);
        }
        if (prior!=different) ++rows;
    }
    if (!frames || std::getline(a,sa) || a.bad() || b.bad()) throw std::runtime_error("incorrect row count");
    std::cout << frames << " frames x 92 channels + time and shot, " << different
              << " differences in " << rows << " frames, max abs " << maximum << '\n';
    return different?1:0;
}
} // namespace

int main(int argc,char** argv) {
    if (argc!=5) return 2;
    try {
        fs::path output(argv[4]);
        fs::create_directories(output);
        CEngine engine;
        if (!engine.initialize(nullptr,argv[1],true,true) || !engine.ready())
            throw std::runtime_error("engine initialization failed");
        int result=runDriveTest(engine,argv[2],output,true,[](auto&&...){ return false; });
        engine.shutdown();
        if (result) throw std::runtime_error("input or simulation failed with code "+std::to_string(result));
        return compare(output/"drive.csv",argv[3]);
    } catch (const std::exception& e) {
        std::cerr << argv[2] << ": " << e.what() << '\n';
        return 2;
    }
}
