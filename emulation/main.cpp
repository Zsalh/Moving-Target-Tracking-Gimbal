// Minimal QEMU transport. Poll the emulated STM32F405 USART1 in lockstep.
// Clock tree, physical baud generation and peripheral startup are out of scope.
#include "../firmware/control.hpp"
using namespace track;
using Word = unsigned;
static Controller controller;
static volatile Word* const uart = reinterpret_cast<volatile Word*>(0x40011000u);

extern "C" void reset();
__attribute__((used, section(".vectors")))
const Word vectors[] = {0x20020000u, reinterpret_cast<Word>(&reset)};

static void send(unsigned char b) {
    while (!(uart[0] & (1u<<7))) {}
    uart[1]=b;
}

extern "C" void reset() {
    *reinterpret_cast<volatile Word*>(0xE000ED88u) |= 0xF << 20;
    asm volatile("dsb\n isb" ::: "memory");
    auto mem = reinterpret_cast<volatile unsigned char*>(&controller);
    for (unsigned i=0; i<sizeof controller; ++i) mem[i]=0;
    uart[3]=(1u<<13)|(1u<<3)|(1u<<2);
    send('G');
    for (;;) {
        Input s;
        auto bytes=reinterpret_cast<unsigned char*>(&s);
        for (unsigned i=0; i<sizeof s; ++i) {
            while (!(uart[0] & (1u<<5))) {}
            bytes[i]=uart[1];
        }
        Output out=controller.step(s);
        auto reply=reinterpret_cast<const unsigned char*>(&out);
        for (unsigned i=0; i<sizeof out; ++i) send(reply[i]);
    }
}
