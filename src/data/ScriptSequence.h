#pragma once

// Tracks the next action. A command advances the sequence only after a successful send.
class ScriptSequence {
public:
    enum class Next { Idle, Target, Home, Finish };
    void start(int points, bool returnHome, bool startAtHome = false) {
        m_size = points;
        m_sent = 0;
        m_returnHome = returnHome;
        m_next = points == 0 ? Next::Finish : (startAtHome ? Next::Home : Next::Target);
    }
    void sent() {
        if (m_next == Next::Target) {
            ++m_sent;
            if (m_returnHome) { m_next = Next::Home; return; }
        }
        m_next = m_sent < m_size ? Next::Target : Next::Finish;
    }
    void stop() { m_next = Next::Idle; }
    Next next() const { return m_next; }
    bool running() const { return m_next != Next::Idle; }
    int sentPoints() const { return m_sent; }

private:
    int m_size = 0;
    int m_sent = 0;
    bool m_returnHome = false;
    Next m_next = Next::Idle;
};
