#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <sstream>
#include <ros_communicator.hpp>

class ParameterSpaceManagerPY : public ParameterSpaceManager
{
public:
    ParameterSpaceManagerPY() = delete;
    ParameterSpaceManagerPY(const pybind11::dict& d, const std::string& name_space) : ParameterSpaceManager(name_space), dict(d) {}
    virtual ~ParameterSpaceManagerPY() override {}

    bool get_obj(const std::string& path, pybind11::object& obj)
    {
        if (path.empty() || path.back() == '.') return false;

        pybind11::dict d = dict;
        std::stringstream ss(path);
        std::vector<std::string> names;
        std::string component;

        while (std::getline(ss, component, '.'))
        {
            if (component == "") return false;
            names.push_back(component);
        }
        if (names.empty()) return false;

        std::string part;

        for (uint32_t i = 0;; i++)
        {
            if (part.empty()) part = names[i];
            else part += "."+names[i];

            if (i == names.size()-1) break;

            if (!d.contains(part)) continue;
            pybind11::object raw  = d[pybind11::str(names[i])];

            if (!pybind11::isinstance<pybind11::dict>(raw)) return false;
            d = raw.cast<pybind11::dict>();
            part.erase();
        }

        if (!d.contains(part)) return false;
        obj = d[pybind11::str(part)];

        return true;
    }

    virtual std::vector<std::shared_ptr<ParameterSpaceManager>> get_array(const std::string path) override
    {
        pybind11::object raw; if (!get_obj(path, raw)) return {};

        if (!pybind11::isinstance<pybind11::list>(raw) && !pybind11::isinstance<pybind11::tuple>(raw)) return {};
        
        auto seq = raw.cast<pybind11::sequence>();

        std::vector<std::shared_ptr<ParameterSpaceManager>> vec(pybind11::len(seq));

        for (uint32_t i = 0; i < vec.size(); i++)
        {
            if (!pybind11::isinstance<pybind11::dict>(seq[i])) return {};

            vec[i] = std::make_shared<ParameterSpaceManagerPY>(seq[i].cast<pybind11::dict>(), name_space+path+"["+std::to_string(i)+"].");
        }

        return vec;
    }

    virtual bool get_parameter(const std::string& path, uint32_t type, Parameter& param) override
    {
        pybind11::object raw; if (!get_obj(path, raw)) return false;

        pybind11::sequence seq;
        if (type == PARAMETER_BOOL_ARRAY || type == PARAMETER_DOUBLE_ARRAY || type == PARAMETER_INT_ARRAY || type == PARAMETER_STRING_ARRAY)
        {
            if (!pybind11::isinstance<pybind11::list>(raw) && !pybind11::isinstance<pybind11::tuple>(raw)) return false;
            seq = raw.cast<pybind11::sequence>();
        }

        switch (type)
        {
            case PARAMETER_BOOL_ARRAY:
                param.BoolArray.reserve(seq.size());
                for (pybind11::handle item : seq)
                {
                    if (!pybind11::isinstance<pybind11::bool_>(item)) return false;
                    param.BoolArray.push_back(item.cast<bool>());
                } return true;

            case PARAMETER_DOUBLE_ARRAY:
                param.DoubleArray.reserve(seq.size());
                for (pybind11::handle item : seq)
                {
                    if (!pybind11::isinstance<pybind11::float_>(item) && (!pybind11::isinstance<pybind11::int_>(item) || pybind11::isinstance<pybind11::bool_>(item))) return false;
                    param.DoubleArray.push_back(item.cast<double>());
                } return true;

            case PARAMETER_INT_ARRAY:
                param.IntArray.reserve(seq.size());
                for (pybind11::handle item : seq)
                {
                    if (!pybind11::isinstance<pybind11::int_>(item) || pybind11::isinstance<pybind11::bool_>(item)) return false;
                    param.IntArray.push_back(item.cast<int64_t>());
                } return true;

            case PARAMETER_STRING_ARRAY:
                param.StringArray.reserve(seq.size());
                for (pybind11::handle item : seq)
                {
                    if (!pybind11::isinstance<pybind11::str>(item)) return false;
                    param.StringArray.push_back(item.cast<std::string>());
                } return true;

            case PARAMETER_BOOL:
                if (!pybind11::isinstance<pybind11::bool_>(raw)) return false;
                param.Bool = raw.cast<bool>(); return true;

            case PARAMETER_DOUBLE:
                if (!pybind11::isinstance<pybind11::float_>(raw) && (!pybind11::isinstance<pybind11::int_>(raw) || pybind11::isinstance<pybind11::bool_>(raw))) return false;
                param.Double = raw.cast<double>(); return true;

            case PARAMETER_INT:
                if (!pybind11::isinstance<pybind11::int_>(raw) || pybind11::isinstance<pybind11::bool_>(raw)) return false;
                param.Int = raw.cast<int64_t>(); return true;

            case PARAMETER_STRING: 
                if (!pybind11::isinstance<pybind11::str>(raw)) return false;
                param.String = raw.cast<std::string>(); return true;

                return true;
            default:
                return false;
        }
    }

    pybind11::dict dict;
};

void robot_main(const std::shared_ptr<ParameterSpaceManager>& pm, const std::shared_ptr<Communicator>& com);

void run_robot(const pybind11::dict& parameters)
{
    auto pm = std::make_shared<ParameterSpaceManagerPY>(parameters, "");
    auto com = ROSCommunicator::construct(pm);
    if (com) robot_main(pm, com);
}

void sim_main(const std::shared_ptr<ParameterSpaceManager>& pm, const std::shared_ptr<Communicator>& com);

void run_sim(const pybind11::dict& parameters)
{
    auto pm = std::make_shared<ParameterSpaceManagerPY>(parameters, "");
    auto com = ROSCommunicator::construct(pm);
    if (com) sim_main(pm, com);
}

PYBIND11_MODULE(pluto, m)
{
    m.def("run_robot", &run_robot, pybind11::arg("parameters"));
    m.def("run_sim", &run_sim, pybind11::arg("parameters"));
}