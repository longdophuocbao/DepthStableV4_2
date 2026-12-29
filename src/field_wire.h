#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// No Arduino dependencies: the host test executes the same encoder as the ESP.
namespace FieldWire {
constexpr size_t WORDS = 172, PAYLOAD = 4*WORDS, MASK = (WORDS+7)/8;
constexpr uint8_t FULL = 0x64, FAST = 0x65, REFRESH = 0x66, EVENT = 0x67;
constexpr size_t MAX_FRAME = PAYLOAD+6;
constexpr size_t ID = 40;

inline uint16_t fieldCRC(const uint8_t* p, size_t length){
    uint16_t c=0xffff;
    while(length--){
        c^=uint16_t(*p++)<<8;
        for(int j=0;j<8;j++) c=(c&0x8000)?(c<<1)^0x1021:c<<1;
    }
    return c;
}

// Word positions are offsets in the V4.4 payload, not CSV indices (timestamp_us is 64-bit).
inline bool config(size_t k) {
    return k==14 || (k>=22 && k<=33) || (k>=35 && k<=37) ||
           (k>=64 && k<=66) || (k>=86 && k<=88);
}
inline bool event(size_t k) {
    return k==3 || k==9 || k==13 || (k>=50 && k<=56) || k==60 || k==61 || k==67;
}
inline bool slow(size_t k) {
    return k==43 || k==44 || (k>=47 && k<=49) || k==57 || k==58 || k==62;
}
inline void put16(uint8_t *p,uint16_t v){p[0]=uint8_t(v);p[1]=uint8_t(v>>8);}
inline uint32_t word(const uint8_t* p, size_t k){
    uint32_t v;
    memcpy(&v,p+4*k,4);
    return v;
}

struct Encoder {
    uint8_t bytes[MAX_FRAME];
    uint8_t last[PAYLOAD], older[PAYLOAD];
    bool valid=false;
    void invalidate(){valid=false;}

    // Every changed word is repeated for two samples. A receiver may lose one
    // frame and still reconstruct the next frame from the previous good one.
    // No float arithmetic, quantization, interpolation or rounding here.
    size_t encode(const void *source){
        const auto *p=static_cast<const uint8_t*>(source);
        const uint32_t id=word(p,ID);
        const bool consecutive=valid && id==word(last,ID)+1u;
        bool key=!consecutive || id%100==0;
        bool changed=false;
        if(!key){
            for(size_t k=0;k<108;k++){
                if(word(p,k)==word(last,k))continue;
                if(config(k) || (k==60 && word(p,k)) || (k==61 && word(p,k)))key=true;
                if(event(k))changed=true;
            }
        }
        bytes[0]=0xaa;
        const bool refresh=id%10==0;
        size_t n=4+MASK;
        if(!key){
            bytes[1]=refresh?REFRESH:(changed?EVENT:FAST);
            memset(bytes+4,0,MASK);
            for(size_t k=0;k<WORDS;k++){
                const auto x=word(p,k);
                // Refresh all non-configuration state at 10 Hz, using zero for
                // absent words. The 1 Hz keyframe is the configuration baseline.
                const bool repeat=x!=word(last,k) || x!=word(older,k);
                const bool send=refresh && !config(k) ? (x!=0 || slow(k) || k==ID)
                    : (repeat || k==ID || (changed && event(k)));
                if(!send)continue;
                if(n+8>MAX_FRAME){key=true;break;}
                bytes[4+k/8]|=uint8_t(1u<<(k%8));
                memcpy(bytes+n,p+4*k,4);
                n+=4;
            }
        }
        const uint16_t fullCRC=fieldCRC(p,PAYLOAD);
        if(key){
            bytes[1]=FULL;
            put16(bytes+2,PAYLOAD);
            memcpy(bytes+4,p,PAYLOAD);
            put16(bytes+4+PAYLOAD,fullCRC);
            n=MAX_FRAME;
        }else{
            put16(bytes+n,fullCRC);
            n+=2;
            put16(bytes+2,n-4);
            put16(bytes+n,fieldCRC(bytes,n)); // includes type, length, mask, payload, reconstructed CRC
            n+=2;
        }
        memcpy(older,consecutive?last:p,PAYLOAD);
        memcpy(last,p,PAYLOAD);
        valid=true;
        return n;
    }
};
} // namespace FieldWire
