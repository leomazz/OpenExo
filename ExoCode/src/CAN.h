/**
 * @file CAN.h
 * @author Chancelor Cuddeback
 * @brief Uses the FlexCan library to send and receive CAN messages.
 * @date 2023-07-18
 * 
 */

#ifndef CAN_H
#define CAN_H

#include "Logger.h"
#include "Arduino.h"

 //Arduino compiles everything in the src folder even if not included so it causes and error for the nano if this is not included.
#if defined(ARDUINO_TEENSY36)  || defined(ARDUINO_TEENSY41)

#include "FlexCAN_T4.h"
#if defined(ARDUINO_TEENSY36)
    static FlexCAN_T4<CAN0, RX_SIZE_256, TX_SIZE_16> Can0;
#elif defined(ARDUINO_TEENSY41)
    static FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> Can0;
#endif

/**
 * @brief CAN class for sending and receiving CAN messages. Singleton
 * 
 */
class CAN 
{
    public:
        /**
         * @brief Get the Singleton object
         * 
         * @return CAN* 
         */
        static CAN* getInstance()
        {
            static CAN* instance = new CAN;
            return instance;
        }

        /**
         * @brief Send a CAN message
         * 
         * @param msg CAN_message_t to send
         */
        void send(CAN_message_t msg)
        {
            if(!Can0.write(msg)) 
            {
                logger::println("Error Sending" + String(msg.id), LogLevel::Error);
            }
        }

        /**
         * @brief Read a CAN message
         * 
         * @return CAN_message_t 
         */
        CAN_message_t read()
        {
            CAN_message_t msg;
            Can0.read(msg);
            return msg;
        }

        /**
         * @brief FSR-free: read the newest frame addressed to motor `id`.
         * All frames waiting in the controller are drained and stored per ID,
         * so a motor never discards a frame that belongs to another motor on
         * the same bus (the original read() handed any frame to whichever
         * motor asked first; the right hip lost ~3/4 of its replies).
         * @param id   motor ID (low byte of the extended ID for AK60v3,
         *             buf[0] for the old AK format)
         * @param extended true for AK60v3 frames
         * @return true if a new frame for this ID was available
         */
        bool read_for(uint8_t id, bool extended, CAN_message_t &out)
        {
            CAN_message_t msg;
            while (Can0.read(msg))
            {
                if (msg.len == 0) continue;
                const uint8_t key = msg.flags.extended ? (uint8_t)(msg.id & 0xFF) : msg.buf[0];
                Slot *s = _slot(key, msg.flags.extended);
                if (s) { s->msg = msg; s->fresh = true; }
            }
            Slot *s = _slot(id, extended);
            if (!s || !s->fresh) return false;
            s->fresh = false;
            out = s->msg;
            return true;
        }

    private:
        struct Slot { CAN_message_t msg; uint8_t key = 0; bool extended = false; bool used = false; bool fresh = false; };
        Slot _slots[8];  /**< newest frame per motor ID (up to 8 motors) */

        Slot* _slot(uint8_t key, bool extended)
        {
            for (auto &s : _slots) if (s.used && s.key == key && s.extended == extended) return &s;
            for (auto &s : _slots) if (!s.used) { s.used = true; s.key = key; s.extended = extended; return &s; }
            return nullptr;   //more than 8 IDs on the bus: ignore the extra ones
        }

        /**
         * @brief Construct a new CAN object and initialize the CAN bus. This is private 
         * because this is a singleton.
         * 
         */
        CAN()
        {   
            Can0.begin();
            Can0.setBaudRate(1000000);
        }
};

#endif
#endif