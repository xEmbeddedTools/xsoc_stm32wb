#pragma once

/*
 *  Copyright (c) xEmbeddedTools team and contributors.
 *  Licensed under the Apache License, Version 2.0. See LICENSE file in the project root for details.
 */

// std
#include <cstdint>

// xmcu
#include <rm0434/clocks/sources/hsi16.hpp>
#include <rm0434/clocks/sources/lse.hpp>
#include <rm0434/clocks/sources/lsi.hpp>
#include <rm0434/rcc.hpp>
#include <rm0434/system/mcu/mcu.hpp>
#include <xmcu/Duration.hpp>
#include <xmcu/non_constructible.hpp>
#include <soc/st/arm/IRQ_config.hpp>
#include <soc/st/arm/Systick.hpp>

namespace xmcu::soc::st::arm::m4::wb::rm0434::utils {
template<typename Period_t> class tick_counter : private non_constructible
{
};
template<> class tick_counter<Milliseconds> : private non_constructible
{
public:
    struct Callback
    {
        using Function = void (*)(std::uint64_t a_cnt, void* a_p_user_data);

        Function function = nullptr;
        void* p_user_data = nullptr;
    };

    template<typename Timer_t, typename Clock_t = void>
    static void enable(Timer_t* a_p_timer, const soc::IRQ_config& a_irq_config, std::uint64_t a_start_cnt) = delete;
    template<typename Timer_t> static void disable() = delete;

    template<typename Timer_t> static void start(bool a_call_handler_on_start = false) = delete;
    template<typename Timer_t> static void stop() = delete;
    template<typename Timer_t> static void update_and_resume() = delete;

    static std::uint64_t get();
    // static std::uint32_t get_ticks_per_period();
    // static std::uint32_t get_current_period_ticks();
    // // static bool is_expired(Milliseconds a_ref);
    // static inline bool is_expired(std::uint64_t a_ref)
    // // {
    // //     // Scoped_guard<nvic> guard;
    // //     // last / most significant word. Those lines don't generate any instructions ;)
    // //     volatile std::uint32_t& cnt_lsw = reinterpret_cast<volatile std::uint32_t*>(&cnt)[0];
    // //     volatile std::uint32_t& cnt_msw = reinterpret_cast<volatile std::uint32_t*>(&cnt)[1];

    // //     while (1) // TODO count iterations...
    // //     {
    // //         // option 1 // do sequence of LDR as wroten
    // //         auto m1 = cnt_msw;
    // //         auto l1 = cnt_lsw;
    // //         auto m2 = cnt_msw;
    // //         if (m1 == m2) return (std::uint64_t { m1 } << 32 | l1) >= a_ref;
    // //     }
    // // }
    // {
    //     // last / most significant word. Those lines don't generate any instructions ;)
    //     volatile std::uint32_t& cnt_lsw = reinterpret_cast<volatile std::uint32_t*>(&cnt)[0];
    //     volatile std::uint32_t& cnt_msw = reinterpret_cast<volatile std::uint32_t*>(&cnt)[1];

    //     std::uint32_t& ref_lsw = reinterpret_cast<std::uint32_t*>(&a_ref)[0];
    //     std::uint32_t& ref_msw = reinterpret_cast<std::uint32_t*>(&a_ref)[1];

    //     std::uint32_t tmp_msw = cnt_msw;
    //     std::uint32_t tmp_lsw = cnt_lsw;
    //     while (true)
    //     {
    //         // assuming a_ref cant be less... otherwise comparsion shuld be added: (cnt_lsw > ref_lsw && tmp_msw ==
    //         // ref_msw)
    //         if (tmp_msw > ref_msw || tmp_lsw >= ref_lsw)
    //         {
    //             return true;
    //         }
    //         if (tmp_msw == cnt_msw)
    //         {
    //             return false;
    //         }
    //     }

    //     // magic of volatile cnt
    //     return 0;
    //     // return cnt < a_ref && cnt < a_ref;
    // }

    static void register_callback(const Callback& a_callback);

private:
    static void update(void*);

    static inline volatile std::uint64_t cnt = 0u;
    static inline void* p_timer = nullptr;

    static Callback callback;
};

template<> void tick_counter<Milliseconds>::enable<soc::Systick>(soc::Systick* a_p_timer,
                                                                 const soc::IRQ_config& a_irq_config,
                                                                 std::uint64_t a_start_cnt);
template<> void tick_counter<Milliseconds>::disable<soc::Systick>();

template<> void tick_counter<Milliseconds>::start<Systick>(bool a_start_handler_immediately);
template<> void tick_counter<Milliseconds>::stop<Systick>();
template<> void tick_counter<Milliseconds>::update_and_resume<Systick>();
} // namespace xmcu::soc::st::arm::m4::wb::rm0434::utils
