// PC-only FFmpeg decoder; no transport queues or unbounded frame history.
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}
#include <cstring>
#include <string>
#include <memory>
#include <stdexcept>
struct Decoder {
    AVCodecContext* context=nullptr;AVFrame* frame=nullptr;SwsContext* sws=nullptr;
    ~Decoder(){sws_freeContext(sws);av_frame_free(&frame);avcodec_free_context(&context);}
};
static thread_local std::string error;
extern "C" {
const char* preview_video_decode_error(){return error.c_str();}
void* preview_video_decode_open(int codec) {
    try{auto d=std::make_unique<Decoder>();const AVCodec* c=avcodec_find_decoder(codec==264?AV_CODEC_ID_H264:codec==265?AV_CODEC_ID_HEVC:AV_CODEC_ID_NONE);
        if(!c)throw std::runtime_error("Video decoder unavailable");d->context=avcodec_alloc_context3(c);d->frame=av_frame_alloc();
        if(!d->context||!d->frame)throw std::bad_alloc();d->context->thread_count=1;d->context->thread_type=FF_THREAD_SLICE;
        d->context->flags|=AV_CODEC_FLAG_LOW_DELAY;d->context->err_recognition=AV_EF_EXPLODE;d->context->max_pixels=4096*2160;
        if(avcodec_open2(d->context,c,nullptr)<0)throw std::runtime_error("Cannot open video decoder");return d.release();
    }catch(const std::exception& e){error=e.what();return nullptr;}
}
int preview_video_decode(void* pointer,const uint8_t* data,size_t size,int64_t pts,int w,int h,uint8_t* output,size_t capacity) {
    try{auto& d=*static_cast<Decoder*>(pointer);
        if(!size||size>16*1024*1024||w<1||h<1||w>4096||h>2160||capacity<size_t(w)*h*3)throw std::runtime_error("Invalid video frame bounds");
        AVPacket* packet=av_packet_alloc();if(!packet)throw std::bad_alloc();
        int r=av_new_packet(packet,size);if(r<0){av_packet_free(&packet);throw std::bad_alloc();}
        memcpy(packet->data,data,size);packet->pts=packet->dts=pts;
        r=avcodec_send_packet(d.context,packet);av_packet_free(&packet);
        if(r<0)throw std::runtime_error("Invalid compressed video packet");
        r=avcodec_receive_frame(d.context,d.frame);if(r==AVERROR(EAGAIN))return 0;
        if(r<0)throw std::runtime_error("Video decode failed");
        if(d.frame->width!=w||d.frame->height!=h||d.frame->pts!=pts||d.frame->decode_error_flags)throw std::runtime_error("Video dimensions/timestamp/integrity mismatch");
        d.sws=sws_getCachedContext(d.sws,w,h,static_cast<AVPixelFormat>(d.frame->format),w,h,AV_PIX_FMT_BGR24,SWS_BILINEAR,nullptr,nullptr,nullptr);
        if(!d.sws)throw std::runtime_error("Cannot create video color conversion");
        const int* coeff=sws_getCoefficients(SWS_CS_ITU601);
        sws_setColorspaceDetails(d.sws,coeff,0,coeff,1,0,1<<16,1<<16);
        uint8_t* planes[]={output,nullptr,nullptr,nullptr};int lines[]={w*3,0,0,0};
        if(sws_scale(d.sws,d.frame->data,d.frame->linesize,0,h,planes,lines)!=h)throw std::runtime_error("Incomplete video conversion");
        av_frame_unref(d.frame);return 1;
    }catch(const std::exception& e){error=e.what();return -1;}
}
void preview_video_decode_close(void* pointer){delete static_cast<Decoder*>(pointer);}
}
