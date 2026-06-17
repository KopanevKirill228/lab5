#pragma once

#include "IEnumerator.h"
#include "Sequence.h"

#include <stdexcept>


template <class T, class U>
Sequence<U>* Map(
    const Sequence<T>* source,
    U (*mapper)(const T&),
    Sequence<U>* (*createResult)()
) {
    if (source == nullptr) {
        throw std::invalid_argument("Map: source is nullptr");
    }

    if (mapper == nullptr) {
        throw std::invalid_argument("Map: mapper is nullptr");
    }

    if (createResult == nullptr) {
        throw std::invalid_argument("Map: createResult is nullptr");
    }

    IEnumerator<T>* enumerator = nullptr;
    Sequence<U>* result = nullptr;

    try {
        result = createResult();

        if (result == nullptr) {
            throw std::runtime_error("Map: createResult returned nullptr");
        }

        enumerator = source->GetEnumerator();

        if (enumerator == nullptr) {
            throw std::runtime_error("Map: enumerator is nullptr");
        }

        while (enumerator->MoveNext()) {
            U mappedValue = mapper(enumerator->GetCurrent());
            Sequence<U>* appendResult = result->Append(mappedValue);

            if (appendResult == nullptr) {
                throw std::runtime_error("Map: append returned nullptr");
            }

            if (appendResult != result) {
                delete result;
                result = appendResult;
            }
        }

        delete enumerator;

        return result;
    }
    catch (...) {
        delete enumerator;
        delete result;

        throw;
    }
}


template <class T, class U>
U Reduce(
    const Sequence<T>* source,
    U (*reducer)(const U&, const T&),
    const U& initialValue
) {
    if (source == nullptr) {
        throw std::invalid_argument("Reduce: source is nullptr");
    }

    if (reducer == nullptr) {
        throw std::invalid_argument("Reduce: reducer is nullptr");
    }

    IEnumerator<T>* enumerator = nullptr;
    U result = initialValue;

    try {
        enumerator = source->GetEnumerator();

        if (enumerator == nullptr) {
            throw std::runtime_error("Reduce: enumerator is nullptr");
        }

        while (enumerator->MoveNext()) {
            result = reducer(result, enumerator->GetCurrent());
        }

        delete enumerator;

        return result;
    }
    catch (...) {
        delete enumerator;

        throw;
    }
}
