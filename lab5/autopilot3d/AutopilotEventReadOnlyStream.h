#pragma once

#include "AutopilotEvent.h"
#include "AutopilotEventParser.h"
#include "../common/streams/ReadOnlyStream.h"

#include <stdexcept>
#include <string>


class AutopilotEventReadOnlyStream : public ReadOnlyStream<AutopilotEvent> {
private:
    // Source stream is not owned by AutopilotEventReadOnlyStream.
    ReadOnlyStream<std::string>* source_;

public:
    explicit AutopilotEventReadOnlyStream(ReadOnlyStream<std::string>* source);

    void Open() override;
    void Close() override;

    bool IsEndOfStream() const override;
    AutopilotEvent Read() override;

    int GetPosition() const override;

    bool IsCanSeek() const override;
    int Seek(int index) override;

    bool IsCanGoBack() const override;
};

#include "AutopilotEventReadOnlyStream.tpp"
