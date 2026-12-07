#pragma once

#include <memory>
#include <unordered_set>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>
#include <stdint.h>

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

struct Parameter
{
    double Double;
    int32_t Int;
    bool Bool;
    std::string String;
    std::vector<double> DoubleArray;
    std::vector<int32_t> IntArray;
    std::vector<bool> BoolArray;
    std::vector<std::string> StringArray;
};

class ParameterManager
{
public:
    virtual std::vector<std::shared_ptr<ParameterManager>> get_array(const std::string name) {return {};}
    virtual bool get_parameter(const std::string& name, uint32_t type, Parameter& param) {return false;}
};

#define _CPP_PARAM_REF(p_ptr, extra_ptr) (*(c_type*extra_ptr)((uint8_t*)(p_ptr) + val_offset))

template<typename T>
class _ParameterBase
{
friend class _UntypedParameterBase;
public:

    std::optional<T> getStrict()
    {
        Parameter p;
        if (!manager->get_parameter(name, type, p)) return std::nullopt;

        return *(T*)((uint8_t*)&p + offset);
    }

    T get(const T& default_val)
    {
        Parameter p;
        if (!manager->get_parameter(name, type, p)) return default_val;

        return *(T*)((uint8_t*)&p + offset);
    }

private:

    _ParameterBase(const std::string& _name, std::shared_ptr<ParameterManager>& _manager, uint32_t _offset, uint32_t _type) :
        manager(_manager), name(_name), offset(_offset), type(_type) {}

    std::shared_ptr<ParameterManager> manager;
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

TYPED_PARAM_IMPL(int32_t, PARAMETER_INT, Int)
TYPED_PARAM_IMPL(double, PARAMETER_DOUBLE, Double)
TYPED_PARAM_IMPL(bool, PARAMETER_BOOL, Bool)
TYPED_PARAM_IMPL(std::string, PARAMETER_STRING, String)

private:

    _UntypedParameterBase(const std::string& _name, std::shared_ptr<ParameterManager>& _manager) : manager(_manager), name(_name) {}
    std::shared_ptr<ParameterManager> manager;
    std::string name;
};

class ParameterSpace
{
public: 
    ParameterSpace() {}
    ParameterSpace(const std::shared_ptr<ParameterManager>& pm) : pm(pm) {}

    std::vector<ParameterSpace> parameterSpaceArray(const std::string& name)
    {
        auto manager_array = pm->get_array(name);
        if (manager_array.empty()) return {};

        std::vector<ParameterSpace> array(manager_array.size());
        for (uint32_t i = 0; i < array.size(); i++) array[i].pm = manager_array[i];
        return array;
    }

    _UntypedParameterBase parameter(const std::string& name)
    {
        return _UntypedParameterBase(name, pm);
    }

protected:
    std::shared_ptr<ParameterManager> pm;
};