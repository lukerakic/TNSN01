#pragma once
#include <stdint.h>

template <typename T, uint8_t SIZE>
class RingBuffer{
    static_assert(SIZE > 0 && (SIZE & (SIZE - 1)) == 0, "SIZE must be a power of two");

    public:
        void push(T value){
            buffer[lastIndex] = value;
            lastIndex = (lastIndex + 1) & (SIZE - 1);
        }

        T getNewest() const{
            return buffer[(lastIndex - 1) & (SIZE - 1)];
        }

        T getElementAtIndexBeforeNewest(uint8_t i) const{
            return buffer[((lastIndex - 1) - i) & (SIZE - 1)];
        }

        void clear(){
            *this = RingBuffer{};
        }

    private:
        uint8_t lastIndex = 0;
        T buffer[SIZE] = {}; //Set all index in array to T's default value
};