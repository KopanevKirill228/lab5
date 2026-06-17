#pragma once


inline AutopilotEventReadOnlyStream::AutopilotEventReadOnlyStream(
    ReadOnlyStream<std::string>* source
)
    : source_(source) {
    if (source_ == nullptr) {
        throw std::invalid_argument("AutopilotEventReadOnlyStream: source is nullptr");
    }
}


inline void AutopilotEventReadOnlyStream::Open() {
    source_->Open();
}


inline void AutopilotEventReadOnlyStream::Close() {
    source_->Close();
}


inline bool AutopilotEventReadOnlyStream::IsEndOfStream() const {
    return source_->IsEndOfStream();
}


inline AutopilotEvent AutopilotEventReadOnlyStream::Read() {
    std::string line = source_->Read();

    return AutopilotEventParser::ParseLine(line);
}


inline int AutopilotEventReadOnlyStream::GetPosition() const {
    return source_->GetPosition();
}


inline bool AutopilotEventReadOnlyStream::IsCanSeek() const {
    return source_->IsCanSeek();
}


inline int AutopilotEventReadOnlyStream::Seek(int index) {
    return source_->Seek(index);
}


inline bool AutopilotEventReadOnlyStream::IsCanGoBack() const {
    return source_->IsCanGoBack();
}
