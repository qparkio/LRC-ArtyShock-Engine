#pragma once
#include <windows.h>
#include <wincodec.h>
#include <wrl/client.h>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <ostream>
#include <vector>

namespace artyshock {
// Compare native-resolution pixels before Present. Ignore the backbuffer's alpha.
// Called only by --render-test. Game initialization never depends on reference PNGs.
inline bool compareReference(const std::filesystem::path& path, const std::vector<uint8_t>& bgra,
                             UINT width, UINT height, std::ostream& report) {
    using Microsoft::WRL::ComPtr;
    if (!width || !height || bgra.size()!=size_t(width)*height*4 || bgra.size()>UINT_MAX) return false;
    struct Apartment {
        HRESULT hr=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
        ~Apartment() { if (SUCCEEDED(hr)) CoUninitialize(); }
    } apartment;
    ComPtr<IWICImagingFactory> factory;
    ComPtr<IWICBitmapDecoder> decoder;
    ComPtr<IWICBitmapFrameDecode> frame;
    ComPtr<IWICFormatConverter> converter;
    UINT w=0,h=0;
    if (FAILED(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&factory))) ||
        FAILED(factory->CreateDecoderFromFilename(path.c_str(),nullptr,GENERIC_READ,
                   WICDecodeMetadataCacheOnDemand,&decoder)) ||
        FAILED(decoder->GetFrame(0,&frame)) || FAILED(frame->GetSize(&w,&h)) ||
        w!=width || h!=height || FAILED(factory->CreateFormatConverter(&converter)) ||
        FAILED(converter->Initialize(frame.Get(),GUID_WICPixelFormat32bppBGRA,
                   WICBitmapDitherTypeNone,nullptr,0,WICBitmapPaletteTypeCustom))) {
        report<<"Cannot read "<<path.filename().string()<<" at requested resolution\n";
        return false;
    }
    std::vector<uint8_t> reference(bgra.size());
    if (FAILED(converter->CopyPixels(nullptr,4*w,UINT(reference.size()),reference.data()))) return false;
    uint64_t error=0;
    for (size_t pixel=0;pixel<bgra.size();pixel+=4)
        for(size_t c=0;c<3;c++)
            error+=std::abs(int(bgra[pixel+c])-int(reference[pixel+c]));
    report<<path.filename().string()<<" RGB MAE = "<<double(error)/(3.0*w*h)<<" / 255\n";
    // Fixed regions are meaningful only for the distributed reference views.
    if(width==1280 && height==720) {
        auto measure=[&](const char* label,UINT x0,UINT y0,UINT x1,UINT y1) {
            uint64_t rgb[2][3]{},white[2]{},delta=0;
            const double n=double(x1-x0)*(y1-y0);
            for (UINT y=y0;y<y1;++y) for (UINT x=x0;x<x1;++x) {
                const auto i=(size_t(y)*width+x)*4;
                const uint8_t* samples[]={reference.data()+i,bgra.data()+i};
                for(int side=0;side<2;++side) {
                    const auto* px=samples[side];
                    for(int c=0;c<3;++c) rgb[side][c]+=px[2-c];
                    if(px[0]>=250 && px[1]>=250 && px[2]>=250) ++white[side];
                }
                for(int c=0;c<3;++c) delta+=std::abs(int(samples[0][c])-int(samples[1][c]));
            }
            report<<"  "<<label<<" MAE="<<delta/(3*n);
            for(int side=0;side<2;++side)
                report<<(side?" run":" ref")<<" RGB="<<rgb[side][0]/n<<","<<rgb[side][1]/n<<","
                      <<rgb[side][2]/n<<" white="<<100.*white[side]/n<<"%";
            report<<"\n";
        };
        if (path.filename()=="Frunze-2005.png") {
            measure("sky",0,0,890,164);
            measure("pavement",370,511,829,666);
            measure("grass",895,577,1078,693);
            measure("leaves",1045,145,1248,334);
            measure("dial",0,592,128,720);
        } else if (path.filename()=="MEGA-2005.png") {
            measure("floor",93,500,425,665);
            measure("lamps",220,0,1180,124);
            measure("hood",604,542,830,643);
            measure("windshield",550,425,737,500);
        }
    }
    return true;
}
} // namespace artyshock
