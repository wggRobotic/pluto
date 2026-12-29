#pragma once

#include <memory>
#include <unordered_set>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>
#include <stdint.h>

#include "logger.hpp"

template<typename T>
struct is_vector : std::false_type {};

template<typename T, typename Allocator>
struct is_vector<std::vector<T, Allocator>> : std::true_type {};

typedef enum parameter_type
{
    PARAMETER_STRING,
    PARAMETER_STRING_ARRAY,
    PARAMETER_INT,
    PARAMETER_INT_ARRAY,
    PARAMETER_DOUBLE,
    PARAMETER_DOUBLE_ARRAY,
    PARAMETER_BOOL,
    PARAMETER_BOOL_ARRAY
} parameter_type;

static const char* const parameter_type_names[] = 
{
    "String",
    "StringArray",
    "Int",
    "IntArray",
    "Double",
    "DoubleArray",
    "Bool",
    "BoolArray"
};

struct Parameter
{
    double Double;
    int64_t Int;
    bool Bool;
    std::string String;
    std::vector<double> DoubleArray;
    std::vector<int64_t> IntArray;
    std::vector<bool> BoolArray;
    std::vector<std::string> StringArray;
};

class ParameterSpaceManager : public Logger
{
public:
    ParameterSpaceManager() = delete;
    ParameterSpaceManager(const std::string& name_space) : Logger("Parameter"), name_space(name_space) {}
    
    virtual ~ParameterSpaceManager() {}
    virtual std::vector<std::shared_ptr<ParameterSpaceManager>> get_array(const std::string name) {return {};}
    virtual bool get_parameter(const std::string& name, uint32_t type, Parameter& param) {return false;}
    
    std::string name_space;
};

template<typename T>
class _ParameterBase
{
friend class _UntypedParameterBase;
public:

    std::optional<T> getStrict(bool log = true)
    {
        Parameter p;
        if (!manager->get_parameter(name, type, p))
        {
            if (log) manager->Log("ERROR: No parameter '%s%s' of type %s found", manager->name_space.c_str(), name.c_str(), parameter_type_names[type]);
            return std::nullopt;
        }

        return std::move(*(T*)((uint8_t*)&p + offset));
    }

    template<typename U = T, typename = std::enable_if_t<!is_vector<U>::value>>
    std::optional<T> getStrict(const std::unordered_set<T>& allowed_values, bool exist_log = true)
    {
        auto p = getStrict(exist_log);
        if (p) if (auto it = allowed_values.find(*p); it == allowed_values.end() && allowed_values.size() > 0)
        {
            std::string list; list.reserve(1000);
            for (auto& v : allowed_values)
            {
                list.append(", ");
                if constexpr (std::is_same_v<T, std::string>) { list.append("'");list.append(v);list.append("'"); }
                else if constexpr (std::is_same_v<T, bool>) list.append(v ? "true" : "false");
                else list.append(std::to_string(v));
            }

            std::string string_value;
            if constexpr (std::is_same_v<T, std::string>) string_value = "'" + *p + "'";
            else if constexpr (std::is_same_v<T, bool>) string_value = (*p ? "true" : "false");
            else string_value = std::to_string(*p);

            manager->Log("ERROR: '%s%s' (%s) value must be in { %s }", manager->name_space.c_str(), name.c_str(), string_value.c_str(), &list.c_str()[2]);

            return std::nullopt;
        }

        return std::move(p);
    }

    template<typename U = T, typename = std::enable_if_t<std::is_same_v<U, double> || std::is_same_v<U, int64_t> >>
    std::optional<T> getStrict(std::optional<T> min, std::optional<T> max, bool exist_log = true)
    {
        auto p = getStrict(exist_log);
        if (p && min && *p < *min) { manager->Log("ERROR: '%s%s' (%s) < %s", manager->name_space.c_str(), name.c_str(), std::to_string(*p).c_str(), std::to_string(*min).c_str()); return std::nullopt; }
        if (p && max && *p > *max) { manager->Log("ERROR: '%s%s' (%s) > %s", manager->name_space.c_str(), name.c_str(), std::to_string(*p).c_str(), std::to_string(*max).c_str()); return std::nullopt; }

        return std::move(p);
    }

    template<typename U = T, typename = std::enable_if_t<std::is_same_v<U, std::string>>>
    std::optional<T> getStrict(bool can_be_empty, std::optional<size_t> max_size, bool exist_log = true)
    {
        auto p = getStrict(exist_log);
        if (p && !can_be_empty && p->empty())       { manager->Log("ERROR: '%s%s' is not allowed to be empty string", manager->name_space.c_str(), name.c_str()); return std::nullopt; }
        if (p && max_size && p->size() > *max_size) { manager->Log("ERROR: '%s%s' \"%s\".size > %zu", manager->name_space.c_str(), name.c_str(), p->c_str(), *max_size); return std::nullopt; }

        return std::move(p);
    }

    template<typename U = T, typename = std::enable_if_t<is_vector<U>::value>>
    std::optional<T> getStrict(uint32_t min_length, uint32_t max_length, bool exist_log = true)
    {
        auto p = getStrict(exist_log);
        if (p && p->size() < min_length)                    { manager->Log("ERROR: '%s%s'.length < %d", manager->name_space.c_str(), name.c_str(), min_length); return std::nullopt; }
        if (p && p->size() > max_length && max_length != 0) { manager->Log("ERROR: '%s%s'.length > %d", manager->name_space.c_str(), name.c_str(), max_length); return std::nullopt; }

        return std::move(p);
    }

    template<typename U = T, typename = std::enable_if_t<std::is_same_v<U, std::vector<double>> || std::is_same_v<U, std::vector<int64_t>> >>
    std::optional<T> getStrict(uint32_t min_length, uint32_t max_length, std::optional<typename U::value_type> elem_min, std::optional<typename U::value_type> elem_max, bool exist_log = true)
    {
        auto p = getStrict(min_length, max_length, exist_log);
        if (p) for (uint32_t i = 0; i < p->size(); i++)
        {
            typename U::value_type e = p->at(i);
            if (elem_min && e < *elem_min) { manager->Log("ERROR: '%s%s[%d]' (%s) < %s", manager->name_space.c_str(), name.c_str(), i, std::to_string(e).c_str(), std::to_string(*elem_min).c_str()); return std::nullopt; }
            if (elem_max && e > *elem_max) { manager->Log("ERROR: '%s%s[%d]' (%s) > %s", manager->name_space.c_str(), name.c_str(), i, std::to_string(e).c_str(), std::to_string(*elem_max).c_str()); return std::nullopt; }
        }
        return std::move(p);
    }

    T get(const T& default_val, bool log = false)
    {
        auto p = getStrict(log);
        return (p ? *p : default_val);
    }

    template<typename U = T, typename = std::enable_if_t<!is_vector<U>::value>>
    T get(const T& default_val, const std::unordered_set<T>& allowed_values, bool exist_log = false)
    {
        auto p = getStrict(allowed_values, exist_log);
        return (p ? *p : default_val);
    }

    template<typename U = T, typename = std::enable_if_t<std::is_same_v<U, double> || std::is_same_v<U, int64_t> >>
    T get(const T& default_val, std::optional<T> min, std::optional<T> max, bool exist_log = false)
    {
        auto p = getStrict(min, max, exist_log);
        return (p ? *p : default_val);
    }

    template<typename U = T, typename = std::enable_if_t<is_vector<U>::value>>
    T get(const T& default_val, uint32_t min_length, uint32_t max_length, bool exist_log = false)
    {
        auto p = getStrict(min_length, max_length, exist_log);
        return (p ? *p : default_val);
    }

    template<typename U = T, typename = std::enable_if_t<std::is_same_v<U, std::vector<double>> || std::is_same_v<U, std::vector<int64_t>> >>
    T get(const T& default_val, uint32_t min_length, uint32_t max_length, std::optional<typename U::value_type> elem_min, std::optional<typename U::value_type> elem_max, bool exist_log = false)
    {
        auto p = getStrict(min_length, max_length, elem_min, elem_max, exist_log);
        return (p ? *p : default_val);
    }

private:

    _ParameterBase() = delete;
    _ParameterBase(const std::string& _name, std::shared_ptr<ParameterSpaceManager>& _manager, uint32_t _offset, uint32_t _type) :
        manager(_manager), name(_name), offset(_offset), type(_type) {}

    std::shared_ptr<ParameterSpaceManager> manager;
    std::string name;
    uint32_t type, offset;
};

class _UntypedParameterBase
{
friend class ParameterSpace;
public:

#define TYPED_PARAM_IMPL(_type, _param_type, _param_name)\
    _ParameterBase<_type> as##_param_name()\
    {\
        return _ParameterBase<_type>(name, manager, offsetof(Parameter, _param_name), _param_type);\
    }\
    _ParameterBase<std::vector<_type>> as##_param_name##Array()\
    {\
        return _ParameterBase<std::vector<_type>>(name, manager, offsetof(Parameter, _param_name##Array), _param_type##_ARRAY);\
    }\

TYPED_PARAM_IMPL(int64_t, PARAMETER_INT, Int)
TYPED_PARAM_IMPL(double, PARAMETER_DOUBLE, Double)
TYPED_PARAM_IMPL(bool, PARAMETER_BOOL, Bool)
TYPED_PARAM_IMPL(std::string, PARAMETER_STRING, String)

private:
    _UntypedParameterBase() = delete;
    _UntypedParameterBase(const std::string& _name, std::shared_ptr<ParameterSpaceManager>& _manager) : manager(_manager), name(_name) {}
    std::shared_ptr<ParameterSpaceManager> manager;
    std::string name;
};

class ParameterSpace
{
public: 
    ParameterSpace() = delete;
    ParameterSpace(const std::shared_ptr<ParameterSpaceManager>& pm) : pm(pm) {}

    std::vector<ParameterSpace> parameterSpaceArray(const std::string& name)
    {
        auto manager_array = pm->get_array(name);
        if (manager_array.empty()) return {};

        std::vector<ParameterSpace> array; array.reserve(manager_array.size());
        for (uint32_t i = 0; i < manager_array.size(); i++) array.emplace_back(manager_array[i]);
        return array;
    }

    _UntypedParameterBase parameter(const std::string& name)
    {
        return _UntypedParameterBase(name, pm);
    }

protected:
    std::shared_ptr<ParameterSpaceManager> pm;
};