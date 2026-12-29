#include "../src/field_wire.h"
#include <stdio.h>
int main(int argc,char **argv){
    if(argc!=3)return 1;
    FILE *in=fopen(argv[1],"rb"), *out=fopen(argv[2],"wb");
    if(!in||!out)return 2;
    FieldWire::Encoder encoder{};
    uint8_t p[688];
    while(fread(p,1,sizeof p,in)==sizeof p){
        size_t n=encoder.encode(p);
        if(fwrite(encoder.bytes,1,n,out)!=n)return 3;
    }
    return ferror(in)||fclose(out);
}
