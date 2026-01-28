/**
 * \file get_current_key.hpp
 * \brief Provides the CurrentKeyGetter class to get instantaneous keypress from the keyboard
 *
 * \copyright
 * Copyright (c) 2025 Piaggio Fast Forward (PFF), Inc.
 * All Rights Reserved. Reproduction, publication,
 * or re-transmittal not allowed without written permission of PFF, Inc.
 */

#pragma once

#include <unistd.h>
#include <termios.h>
#include <cerrno> 
#include <cstring>
#include <iostream>
#include <shared_mutex>

/**
 * @brief class for getting the currently pressed keyboard key (if any)
 * @note by default, when you press and hold a key, there will be a slight delay before that key gets triggered repeatedly. 
 *       To disable this, go to settings->universal access->typing->repeat keys and set the delay slider to a smaller (but not minimum!) value
 */
class CurrentKeyGetter {
public:
    /**
     * @brief Construct a new Current Key Getter object
     * 
     * @param polling_frequency frequency to check for new key presses (Hz)
     */
    CurrentKeyGetter(float polling_frequency = 100) {

        // set the loop period
        m_loop_period = std::chrono::milliseconds(int(1e3f/polling_frequency));

        // start the key acquisition thread
        m_keyboard_input_thread = std::thread(&CurrentKeyGetter::checkKeyboardInput, this);
        // attempt to record the original terminal settings
        tcgetattr(0, &m_og_settings);
        if (tcgetattr(0, &m_og_settings) < 0) {
            std::cout << "error getting terminal settings: " << std::strerror(errno) << std::endl;
        }

        // setup one-char-read terminal settings
        m_one_char_read_settings = m_og_settings;
        m_one_char_read_settings.c_lflag &= ~(ICANON | ECHO);  // turn off line buffering and echoing
        // set control characters
        m_one_char_read_settings.c_cc[VMIN]  = 0;
        m_one_char_read_settings.c_cc[VTIME] = 1;
    }

    ~CurrentKeyGetter() {
        // reset the terminal settings
        // re-enable line buffering and echo
        if (tcsetattr(0, TCSANOW, &m_og_settings) < 0) {
            std::cout << "error resetting terminal settings: " << std::strerror(errno) << std::endl;
        }

        // stop the key acquisition thread
        m_shutdown.store(true);
        m_keyboard_input_thread.join();
    }

    /**
     * @brief attempt to read the latest character from the keyboard
     *
     * @return the key read from the keybaord (a value of 0 means no key was pressed)
     */
    char readKey() {

        char pressed_key = 0;

        // update the terminal settings
        if (tcsetattr(0, TCSANOW, &m_one_char_read_settings) < 0) {
            std::cout << "error setting terminal settings: " << std::strerror(errno) << std::endl;
        }

        // read the pressed key
        if (read(0, &pressed_key, 1) < 0) {
            std::cout << "error reading key: " << std::strerror(errno) << std::endl;
        }
        // reset terminal settings
        if (tcsetattr(0, TCSANOW, &m_og_settings) < 0) {
            std::cout << "error resetting terminal settings: " << std::strerror(errno) << std::endl;
        }

        return pressed_key;
    }

    /**
     * @brief thread funciton for checking new keyboard input
     */
    void checkKeyboardInput() {

        std::chrono::time_point<std::chrono::steady_clock, std::chrono::nanoseconds> next_loop_time = std::chrono::steady_clock::now();

        while (!m_shutdown.load()) {

            // set the time to start the next loop
            next_loop_time = next_loop_time + m_loop_period;

            // check for a key press
            char key_press = readKey();
            if (key_press != static_cast<char>(0)) {
                // record that a key has been pressed
                m_key_pressed.store(true);
                std::unique_lock key_lock(m_command_key_mutex);
                // update the most recent key stored
                m_last_key_pressed = key_press;
            } else {
                // record that no keys are pressed
                m_key_pressed.store(false);
            }

            // sleep until the next loop
            std::this_thread::sleep_until(next_loop_time);
        }
    }

    /**
     * @brief Get the latest key read from the keyboard (a value of 0 means no key was read)
     * 
     * @return a pair where the first value is the last key that was pressed and the second value indicates if this key is currently pressed
     */
    std::pair<char, bool> getLatestKey() {
        std::shared_lock key_lock(m_command_key_mutex);
        return {m_last_key_pressed, m_key_pressed.load()};
    };

    /**
     * @brief shutdown the key acquisition thread
     */
    void shutdown() {
        m_shutdown.store(true);
    }

private:


    // keyboard input processing
    struct termios m_og_settings;  ///< original settings for the terminal
    struct termios m_one_char_read_settings;  ///< settings for reading a single terminal character

    std::thread               m_keyboard_input_thread;  ///< thread to handle keyboard input
    std::shared_mutex         m_command_key_mutex;  ///< mutex protecting last-held key
    std::atomic<bool>         m_key_pressed{ false };  ///< whether a new key press has been detected
    char                      m_last_key_pressed = 0;  ///< last key pressed
    std::atomic<bool>         m_shutdown{ false };  ///< whether the key getter is shutdown
    std::chrono::milliseconds m_loop_period;  ///< expected period of key acquisition loop
};