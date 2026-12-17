/*
 *  Copyright (c) xEmbeddedTools team and contributors.
 *  Licensed under the Apache License, Version 2.0. See LICENSE file in the project root for details.
 */

// this
#include <rm0434/peripherals/I2C/I2C.hpp>

// xmcu
#include <xmcu/Frequency.hpp>
#include <xmcu/bit.hpp>

namespace xmcu::soc::st::arm::m4::wb::rm0434 {
using namespace xmcu;
using namespace xmcu::soc::st::arm::m4::wb::rm0434::system;
using namespace xmcu::soc::st::arm::m4::wb::rm0434::peripherals;
using namespace xmcu::soc::st::arm::m4::wb::rm0434::clocks;
using namespace xmcu::soc::st::arm::m4::wb::rm0434::clocks::sources;

enum class Clk_Sel
{
    PCLK = 0b00,
    SYSCLK = 0b01,
    HSI16 = 0b10
};

static std::uint32_t get_freq(Clk_Sel a_sel)
{
    switch (a_sel)
    {
        case Clk_Sel::PCLK:
            return pclk<1u>::get_frequency_Hz();
        case Clk_Sel::SYSCLK:
            return sysclk<1u>::get_frequency_Hz();
        case Clk_Sel::HSI16:
            return hsi16::get_frequency_Hz();
        default: {
            [[maybe_unused]] bool is_valid_clock_selection = false;
            hkm_assert(is_valid_clock_selection);
            return 0;
        }
    }
}

template<std::uint32_t id> void enable_rcc_impl(Clk_Sel a_sel, bool a_enable_in_lp) = delete;

template<> void enable_rcc_impl<0x01u>(Clk_Sel a_sel, bool a_enable_in_lp)
{
    bit::flag::set(&RCC->CCIPR, RCC_CCIPR_I2C1SEL, static_cast<std::uint32_t>(a_sel) << RCC_CCIPR_I2C1SEL_Pos);
    bit::flag::set(&RCC->APB1ENR1, RCC_APB1ENR1_I2C1EN);

    if (true == a_enable_in_lp)
    {
        bit::flag::set(&(RCC->APB1SMENR1), RCC_APB1SMENR1_I2C1SMEN);
    }
    else
    {
        bit::flag::clear(&(RCC->APB1SMENR1), RCC_APB1SMENR1_I2C1SMEN);
    }
}

template<> void enable_rcc_impl<0x03u>(Clk_Sel a_sel, bool a_enable_in_lp)
{
    bit::flag::set(&RCC->CCIPR, RCC_CCIPR_I2C3SEL, static_cast<std::uint32_t>(a_sel) << RCC_CCIPR_I2C3SEL_Pos);
    bit::flag::set(&RCC->APB1ENR1, RCC_APB1ENR1_I2C3EN);

    if (true == a_enable_in_lp)
    {
        bit::flag::set(&(RCC->APB1SMENR1), RCC_APB1SMENR1_I2C3SMEN);
    }
    else
    {
        bit::flag::clear(&(RCC->APB1SMENR1), RCC_APB1SMENR1_I2C3SMEN);
    }
}

#if defined(XMCU_I2C1_PRESENT)
template<> void rcc<I2C, I2C::_1>::enable<pclk<1u>>(bool a_enable_in_lp)
{
    return enable_rcc_impl<1u>(Clk_Sel::PCLK, a_enable_in_lp);
}
template<> void rcc<I2C, I2C::_1>::enable<rcc<mcu<1u>>>(bool a_enable_in_lp)
{
    return enable_rcc_impl<1u>(Clk_Sel::SYSCLK, a_enable_in_lp);
}
template<> void rcc<I2C, I2C::_1>::enable<hsi16>(bool a_enable_in_lp)
{
    return enable_rcc_impl<1u>(Clk_Sel::HSI16, a_enable_in_lp);
}
void rcc<I2C, I2C::_1>::disable()
{
    bit::flag::clear(&RCC->CCIPR, RCC_CCIPR_I2C1SEL);
    bit::flag::clear(&RCC->APB1ENR1, RCC_APB1ENR1_I2C1EN);

    bit::flag::clear(&RCC->APB1SMENR1, RCC_APB1SMENR1_I2C1SMEN);
}
std::uint32_t rcc<I2C, I2C::_1>::get_frequency_Hz()
{
    std::uint32_t reg_flags = bit::flag::get(RCC->CCIPR, RCC_CCIPR_I2C1SEL) >> RCC_CCIPR_I2C1SEL_Pos;
    return get_freq(static_cast<Clk_Sel>(reg_flags));
}
#endif
#if defined(XMCU_I2C3_PRESENT)
template<> void rcc<I2C, I2C::_3>::enable<pclk<1u>>(bool a_enable_in_lp)
{
    return enable_rcc_impl<3u>(Clk_Sel::PCLK, a_enable_in_lp);
}
template<> void rcc<I2C, I2C::_3>::enable<rcc<mcu<1u>>>(bool a_enable_in_lp)
{
    return enable_rcc_impl<3u>(Clk_Sel::SYSCLK, a_enable_in_lp);
}
template<> void rcc<I2C, I2C::_3>::enable<hsi16>(bool a_enable_in_lp)
{
    return enable_rcc_impl<3u>(Clk_Sel::HSI16, a_enable_in_lp);
}
void rcc<I2C, I2C::_3>::disable()
{
    bit::flag::clear(&RCC->CCIPR, RCC_CCIPR_I2C3SEL);
    bit::flag::clear(&RCC->APB1ENR1, RCC_APB1ENR1_I2C3EN);

    bit::flag::clear(&RCC->APB1SMENR1, RCC_APB1SMENR1_I2C3SMEN);
}
std::uint32_t rcc<I2C, I2C::_3>::get_frequency_Hz()
{
    std::uint32_t reg_flags = bit::flag::get(RCC->CCIPR, RCC_CCIPR_I2C3SEL) >> RCC_CCIPR_I2C3SEL_Pos;
    return get_freq(static_cast<Clk_Sel>(reg_flags));
}
#endif
} // namespace xmcu::soc::st::arm::m4::wb::rm0434

namespace xmcu::soc::st::arm::m4::wb::rm0434::peripherals {
class Transfer_config
{
public:
    Transfer_config(I2C_TypeDef* a_p_registers, std::size_t a_size);
    ~Transfer_config();
    std::size_t set_size(bool);
    void configure(std::uint32_t);
    void start_read();
    void start_write();
    void transmission_restart();

private:
    I2C_TypeDef* p_registers;
    std::size_t remaining_size;
    std::uint32_t cr2 = 0; // buffer to minimize write access to register
    bool inline is_last_part()
    {
        return 256 > this->remaining_size;
    }
};

Transfer_config::Transfer_config(I2C_TypeDef* a_p_registers, std::size_t a_size)
    : p_registers { a_p_registers }
    , remaining_size { a_size }
{
    if (false == this->is_last_part())
    {
        bit::flag::set(&this->cr2, I2C_CR2_RELOAD);
    }
}

Transfer_config::~Transfer_config()
{
    if (false == bit::flag::is(this->p_registers->CR2, I2C_CR2_AUTOEND))
    {
        // using re-start - dont need clear stop flag, and CR2 register.
        while (false == bit::is_any(this->p_registers->ISR, I2C_ISR_TC|I2C_ISR_STOPF)) continue;
        // bit::flag::set(&this->p_registers->ICR, I2C_ICR_NACKCF);
        return;
    }
    {
        while (false == bit::flag::is(this->p_registers->ISR, I2C_ISR_STOPF)) continue;
        bit::flag::set(&this->p_registers->ICR, I2C_ICR_STOPCF);
        this->p_registers->CR2 = 0;
    }
}

void Transfer_config::configure(std::uint32_t a_adr)
{
    hkm_assert(a_adr & 0xFE); // 7 bit shitfed
    // here we have difference between 7/10 bit
    // 7 bit witten from bit 1
    // 10 bit witten from bit 0

    // Configure slave address
    bit::flag::set(&this->cr2, I2C_CR2_SADD, a_adr << I2C_CR2_SADD_Pos);
}

std::size_t Transfer_config::set_size(bool a_end)
{
    // NBYTES = N
    std::size_t transfer_size = this->is_last_part() ? this->remaining_size : 0xFF;
    // check size and need of reload set
    bit::flag::set(&this->cr2, I2C_CR2_NBYTES, transfer_size << I2C_CR2_NBYTES_Pos);
    if (this->is_last_part())
    {
        bit::flag::clear(&this->cr2, I2C_CR2_RELOAD);
        // only for last part...
        bit::flag::set(&this->cr2, I2C_CR2_AUTOEND, a_end << I2C_CR2_AUTOEND_Pos);
    }
    this->remaining_size -= transfer_size;

    return transfer_size;
}

void Transfer_config::start_read()
{
    bit::flag::set(&this->cr2, I2C_CR2_RD_WRN);
    this->p_registers->CR2 = this->cr2 | I2C_CR2_START;
}

void Transfer_config::start_write()
{
    bit::flag::clear(&this->cr2, I2C_CR2_RD_WRN);
    this->p_registers->CR2 = this->cr2 | I2C_CR2_START;
}

void Transfer_config::transmission_restart()
{
    this->p_registers->CR2 = this->cr2;
}

I2C::Polling::Polling(I2C_TypeDef* a_p_registers)
    : p_registers { a_p_registers }
{
}

bool I2C::enable()
{
    std::uint32_t timing;
    bit::flag::clear(&this->p_registers->CR1, I2C_CR1_PE);
    __ISB();
    // bit::flag::set(&this->p_registers->CR1, I2C_CR1_ANFOFF); // analog filter

    switch (get_clk())
    {
        case 32_MHz: // t_clk = 0.3125ns 312,5us
            // temporary from cube:
            //          'PRESC: 937,5us
            //          ' 'reserved
            //          '   'SCLDEL 625us
            //          '   ' 'SDADEL' 0
            //          '   ' ' 'SCLH' 31,25us
            //          '   ' ' '  'SCLL' 84,375us
            timing = 0x0'2'0'1'0'09'1A; // 250kHz
            // alternatives...
            // timing = 0x0'3'0'3'2'03'04; // 555kHz
            // timing = 0x0'1'0'3'2'03'04; // 888kHz
            break;
        case 64_MHz: // t_clk = 156,25us
            // temporary from cube:
            // TODO make dedicated calculations
            //          'PRESC
            //          ' 'reserved
            //          '   'SCLDEL
            //          '   ' 'SDADEL'
            //          '   ' ' 'SCLH'
            //          '   ' ' '  'SCLL'
            // timing = 0x0'4'0'1'0'09'1A; // 160kHz
            timing = 0x0'3'0'1'0'09'1A; // 370kHz
            // timing = 0x0'2'0'1'0'09'1A; // 250kHz
            // timing = 0x0'1'0'3'2'03'04; // 1400KHz
            // timing = 0x0'3'0'3'2'03'04; // 960kHz
            // timing = 0x0'7'0'3'2'03'04; // 600kHz
            timing = 0x0'9'0'3'2'03'04; // 500kHz
            // timing = 0x0'A'0'3'2'03'04; // 460kHz
            break;
        case 8_MHz:
            // TODO make dedicated calculations
            //          'PRESC
            //          ' 'reserved
            //          '   'SCLDEL
            //          '   ' 'SDADEL'
            //          '   ' ' 'SCLH'
            //          '   ' ' '  'SCLL'
            timing = 0x0'0'0'3'1'03'09; // 400kHz from RM
            // timing = 0x0'5'0'1'0'09'1A;
            break;
        default:
            [[maybe_unused]] bool unsuported_clock_frequency = false;
            hkm_assert(unsuported_clock_frequency);
            return false;
    }
    this->p_registers->TIMINGR = timing;
    // i2c must be configured first...
    bit::flag::set(&this->p_registers->CR1, I2C_CR1_PE);
    return true;
}

I2C::Transfer_result
I2C::Polling::transmit(I2C::Address a_adr, Not_null<const void*> a_p_data, std::size_t a_size, bool a_is_auto_end)
{
    const std::uint8_t* p_data = reinterpret_cast<const std::uint8_t*>(a_p_data.get());
    Transfer_config transfer { this->p_registers, a_size };
    std::size_t transfer_size = transfer.set_size(a_is_auto_end);
    transfer.configure(a_adr);
    transfer.start_write();

    while (true)
    {
        std::size_t i = 0;
        while (i < transfer_size)
        {
            if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_NACKF))
            {
                this->p_registers->ICR = I2C_ICR_NACKCF;
                return Transfer_result::nack;
            }
            if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_ARLO))
            {
                this->p_registers->ICR = I2C_ICR_ARLOCF;
                return I2C::Transfer_result::arbitration_lost;
            }
            if (false == bit::flag::is(this->p_registers->ISR, I2C_ISR_TXIS))
            {
                continue;
            }
            // write
            this->p_registers->TXDR = *(p_data++);
            ++i;
        }
        if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_TC))
        { // This flag is set by hardware when RELOAD = 0, AUTOEND = 0 and NBYTES data have been transferred
            this->p_registers->ICR = I2C_ICR_NACKCF;
            return Transfer_result::ok;
        }
        if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_TCR))
        { // This flag is set by hardware when RELOAD = 1 and NBYTES data have been transferred
            transfer_size = transfer.set_size(a_is_auto_end);

            transfer.transmission_restart();
        }
        else
        {
            return Transfer_result::ok;
        }
    }
}

I2C::Transfer_result
I2C::Polling::receive(Address a_adr, Not_null<void*> a_p_data, std::size_t a_size, bool a_is_auto_end)
{
    std::uint8_t* p_data = reinterpret_cast<std::uint8_t*>(a_p_data.get());
    Transfer_config transfer { this->p_registers, a_size };
    std::size_t transfer_size = transfer.set_size(a_is_auto_end);
    transfer.configure(a_adr);
    transfer.start_read();
    // be careful when debuging with memory preview because reading RXDR clear RXNE flag
    // so (1) when ICD read RXDR before CPU - program lose data...
    // so (2) don't stop program between start and read RXDR

    while (true)
    {
        std::size_t i = 0;
        while (i < transfer_size)
        {
            // Think about it... NACK
            if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_NACKF))
            {
                this->p_registers->ICR = I2C_ICR_NACKCF;
                return Transfer_result::nack;
            }
            // perhaps is possible
            if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_ARLO))
            {
                this->p_registers->ICR = I2C_ICR_ARLOCF;
                return I2C::Transfer_result::arbitration_lost;
            }
            if (false == bit::flag::is(this->p_registers->ISR, I2C_ISR_RXNE))
            {
                continue;
            }
            // read
            *(p_data++) = this->p_registers->RXDR;
            ++i;
        }
        if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_TC))
        { // This flag is set by hardware when RELOAD = 0, AUTOEND = 0 and NBYTES data have been transferred
            return Transfer_result::ok;
            // next start will be repeated start so we need new chunk of data, from another call
        }
        if (true == bit::flag::is(this->p_registers->ISR, I2C_ISR_TCR))
        { // This flag is set by hardware when RELOAD = 1 and NBYTES data have been transferred
            transfer_size = transfer.set_size(a_is_auto_end);

            transfer.transmission_restart();
        }
        else
        {
            return Transfer_result::ok;
        }
    }

    return Transfer_result::nack;
}
} // namespace xmcu::soc::st::arm::m4::wb::rm0434::peripherals
