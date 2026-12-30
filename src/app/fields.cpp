#include "fields.hpp"

#include "engine_text.hpp"
#include "plane_text.hpp"
#include "shell_text.hpp"
#include "solid_text.hpp"
#include "time_function_text.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/measure.hpp>
#include <fem/geom/mesh_options.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/geom/ucs.hpp>
#include <fem/setup/actions.hpp>

#include <QCoreApplication>
#include <QLocale>
#include <QRegularExpression>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iterator>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

namespace fem::app {

namespace {

namespace q = setup::quantity;

// The translation context of the field labels.
class FieldText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::FieldText)
};

QString text(const std::string& s)
{
    return QString::fromStdString(s);
}

constexpr setup::Quantity kWarpingSpring{.force = 1, .length = 3};
constexpr setup::Quantity kPerLength{.length = -1};
// REQ-025-13: the stiffness of a face spring, force per area per length.
constexpr setup::Quantity kSpringPerArea{.force = 1, .length = -3};

bool inRange(double v, Range range)
{
    if (!std::isfinite(v)) {
        return false;
    }
    switch (range) {
    case Range::Any:
        return true;
    case Range::Positive:
        return v > 0.0;
    case Range::NonNegative:
        return v >= 0.0;
    case Range::Poisson:
        return v > -1.0 && v < 0.5;
    }
    return false;
}

// The part of an item a field reads and writes: the item itself, or the
// action of a load.
template <typename T>
T& part(setup::Item& item)
{
    if constexpr (std::is_same_v<T, setup::MaterialItem> || std::is_same_v<T, setup::SectionItem> ||
                  std::is_same_v<T, setup::BarAssignment> ||
                  std::is_same_v<T, setup::ConnectionItem> ||
                  std::is_same_v<T, setup::OffsetItem> ||
                  std::is_same_v<T, setup::FoundationItem> ||
                  std::is_same_v<T, setup::WarpingEndItem> ||
                  std::is_same_v<T, setup::SupportItem> || std::is_same_v<T, setup::LoadCase> ||
                  std::is_same_v<T, setup::Combination> ||
                  std::is_same_v<T, setup::PlaneAssignmentItem> ||
                  std::is_same_v<T, setup::SpringItem> || std::is_same_v<T, setup::NodalMassItem> ||
                  std::is_same_v<T, setup::SolidAssignmentItem> ||
                  std::is_same_v<T, setup::ShellAssignmentItem> ||
                  std::is_same_v<T, setup::SolidConnectionItem>) {
        return std::get<T>(item);
    } else {
        return std::get<T>(std::get<setup::LoadItem>(item).action);
    }
}

template <typename T>
const T& part(const setup::Item& item)
{
    return part<T>(const_cast<setup::Item&>(item)); // NOLINT(cppcoreguidelines-pro-type-const-cast)
}

// The builders of fields of a part T.
template <typename T>
class Fields
{
public:
    explicit Fields(std::vector<Field>& out)
        : m_out(out)
    {}

    void number(const QString& label, setup::Quantity quantity, Range range,
                const std::function<double&(T&)>& at)
    {
        m_out.push_back({.label = label,
                         .kind = FieldKind::Number,
                         .quantity = quantity,
                         .optional = false,
                         .range = range,
                         .choices = {},
                         .get =
                             [at](const setup::Item& i) {
                                 return FieldValue{at(const_cast<T&>(part<T>(i)))}; // NOLINT
                             },
                         .set =
                             [at, range](setup::Item& i, const FieldValue& v) {
                                 const auto* d = std::get_if<double>(&v);
                                 if (d == nullptr || !inRange(*d, range)) {
                                     return false;
                                 }
                                 at(part<T>(i)) = *d;
                                 return true;
                             }});
    }

    void optional(const QString& label, setup::Quantity quantity, Range range,
                  const std::function<std::optional<double>&(T&)>& at)
    {
        m_out.push_back({.label = label,
                         .kind = FieldKind::Number,
                         .quantity = quantity,
                         .optional = true,
                         .range = range,
                         .choices = {},
                         .get = [at](const setup::Item& i) -> FieldValue {
                             const auto& v = at(const_cast<T&>(part<T>(i))); // NOLINT
                             return v ? FieldValue{*v} : FieldValue{};
                         },
                         .set =
                             [at, range](setup::Item& i, const FieldValue& v) {
                                 if (std::holds_alternative<std::monostate>(v)) {
                                     at(part<T>(i)).reset();
                                     return true;
                                 }
                                 const auto* d = std::get_if<double>(&v);
                                 if (d == nullptr || !inRange(*d, range)) {
                                     return false;
                                 }
                                 at(part<T>(i)) = *d;
                                 return true;
                             }});
    }

    void vector(const QString& label, setup::Quantity quantity,
                const std::function<Eigen::Vector3d&(T&)>& at)
    {
        m_out.push_back({.label = label,
                         .kind = FieldKind::Vector,
                         .quantity = quantity,
                         .optional = false,
                         .range = Range::Any,
                         .choices = {},
                         .get =
                             [at](const setup::Item& i) {
                                 return FieldValue{at(const_cast<T&>(part<T>(i)))}; // NOLINT
                             },
                         .set =
                             [at](setup::Item& i, const FieldValue& v) {
                                 const auto* x = std::get_if<Eigen::Vector3d>(&v);
                                 if (x == nullptr || !x->allFinite()) {
                                     return false;
                                 }
                                 at(part<T>(i)) = *x;
                                 return true;
                             }});
    }

    void flag(const QString& label, const std::function<bool&(T&)>& at)
    {
        m_out.push_back({.label = label,
                         .kind = FieldKind::Flag,
                         .quantity = {},
                         .optional = false,
                         .range = Range::Any,
                         .choices = {},
                         .get =
                             [at](const setup::Item& i) {
                                 return FieldValue{at(const_cast<T&>(part<T>(i)))}; // NOLINT
                             },
                         .set =
                             [at](setup::Item& i, const FieldValue& v) {
                                 const auto* b = std::get_if<bool>(&v);
                                 if (b == nullptr) {
                                     return false;
                                 }
                                 at(part<T>(i)) = *b;
                                 return true;
                             }});
    }

    // A choice among `choices`, read and written as an index.
    void choice(const QString& label, const QStringList& choices,
                const std::function<int(const T&)>& get, const std::function<void(T&, int)>& set)
    {
        const auto count = static_cast<int>(choices.size());
        m_out.push_back({.label = label,
                         .kind = FieldKind::Choice,
                         .quantity = {},
                         .optional = false,
                         .range = Range::Any,
                         .choices = choices,
                         .get = [get](const setup::Item& i) { return FieldValue{get(part<T>(i))}; },
                         .set =
                             [set, count](setup::Item& i, const FieldValue& v) {
                                 const auto* index = std::get_if<int>(&v);
                                 if (index == nullptr || *index < 0 || *index >= count) {
                                     return false;
                                 }
                                 set(part<T>(i), *index);
                                 return true;
                             }});
    }

    // A name: any text but an empty one.
    void name(const QString& label, const std::function<std::string&(T&)>& at)
    {
        m_out.push_back({.label = label,
                         .kind = FieldKind::Text,
                         .quantity = {},
                         .optional = false,
                         .range = Range::Any,
                         .choices = {},
                         .get =
                             [at](const setup::Item& i) {
                                 return FieldValue{text(at(const_cast<T&>(part<T>(i))))}; // NOLINT
                             },
                         .set =
                             [at](setup::Item& i, const FieldValue& v) {
                                 const auto* s = std::get_if<QString>(&v);
                                 if (s == nullptr || s->trimmed().isEmpty()) {
                                     return false;
                                 }
                                 at(part<T>(i)) = s->trimmed().toStdString();
                                 return true;
                             }});
    }

    // Read-only text.
    void info(const QString& label, const std::function<QString(const T&)>& get)
    {
        m_out.push_back({.label = label,
                         .kind = FieldKind::Info,
                         .quantity = {},
                         .optional = false,
                         .range = Range::Any,
                         .choices = {},
                         .get = [get](const setup::Item& i) { return FieldValue{get(part<T>(i))}; },
                         .set = nullptr});
    }

private:
    std::vector<Field>& m_out;
};

// An enum shown as a choice, by its underlying index.
template <typename E>
int indexOf(E value)
{
    return static_cast<int>(value);
}

template <typename E>
E fromIndex(int index)
{
    return static_cast<E>(index);
}

} // namespace

setup::SupportItem supportOf(SupportPreset preset)
{
    setup::SupportItem support{.id = {}, .targets = {}, .held = {}};
    const auto hold = [&support](core::DofType dof) {
        support.held.at(static_cast<std::size_t>(dof)) = true;
    };
    switch (preset) {
    case SupportPreset::Fixed:
        for (const core::DofType dof : {core::DofType::U, core::DofType::V, core::DofType::W,
                                        core::DofType::RX, core::DofType::RY, core::DofType::RZ}) {
            hold(dof);
        }
        break;
    case SupportPreset::Pinned:
        for (const core::DofType dof : {core::DofType::U, core::DofType::V, core::DofType::W}) {
            hold(dof);
        }
        break;
    case SupportPreset::Roller:
        hold(core::DofType::V);
        break;
    case SupportPreset::Custom:
        break;
    }
    return support;
}

setup::Action newAction(LoadKind kind, setup::UnitSystem units)
{
    switch (kind) {
    case LoadKind::Nodal:
        return core::NodalForce{};
    case LoadKind::Distributed:
        return core::DistributedLoad{};
    case LoadKind::Concentrated:
        return core::ConcentratedLoad{};
    case LoadKind::SelfWeight: {
        const double g = 9.80665 * setup::conversionFactor(setup::UnitSystem::NewtonMetre, units,
                                                           q::kAcceleration);
        return setup::SelfWeight{.acceleration = Eigen::Vector3d(0.0, -g, 0.0)};
    }
    case LoadKind::Temperature:
        return core::TemperatureChange{};
    case LoadKind::Gradient:
        return core::TemperatureGradient{};
    case LoadKind::InitialStrain:
        return core::InitialStrain{};
    case LoadKind::Settlement:
        return setup::Settlement{.dof = core::DofType::V, .value = 0.0};
    case LoadKind::EdgeLoad:
        return newEdgeLoad(setup::EdgeLoad::Kind::Pressure);
    case LoadKind::PlaneInitialStrain:
        return core::PlaneInitialStrain{};
    case LoadKind::FaceLoad:
        return newFaceLoad(core::FaceLoad::Kind::Pressure);
    case LoadKind::SolidInitialStrain:
        return core::SolidInitialStrain{};
    case LoadKind::ShellEdgeLoad:
        return setup::ShellEdgeLoad{};
    case LoadKind::ShellGradient:
        return core::ShellGradient{};
    }
    return core::NodalForce{};
}

bool loadOnNodes(LoadKind kind)
{
    return kind == LoadKind::Nodal || kind == LoadKind::Settlement;
}

bool loadOnEdges(LoadKind kind)
{
    return kind == LoadKind::EdgeLoad || kind == LoadKind::ShellEdgeLoad;
}

bool loadOnFaces(LoadKind kind)
{
    return kind == LoadKind::FaceLoad;
}

int loadGroupDimension(LoadKind kind)
{
    if (loadOnNodes(kind)) {
        return 0;
    }
    if (kind == LoadKind::SolidInitialStrain) {
        return 3;
    }
    return kind == LoadKind::PlaneInitialStrain || kind == LoadKind::FaceLoad ||
                   kind == LoadKind::ShellGradient
               ? 2
               : 1;
}

setup::Action newEdgeLoad(setup::EdgeLoad::Kind kind)
{
    setup::EdgeLoad load;
    load.kind = kind;
    return load;
}

setup::PlaneAssignmentItem newPlaneAssignment(const setup::Document& document)
{
    setup::PlaneAssignmentItem item{.id = {}, .targets = {}, .data = {}};
    for (const setup::Item& i : document.items()) {
        if (const auto* m = std::get_if<setup::MaterialItem>(&i)) {
            item.data.material = m->data.name;
            break;
        }
    }
    return item;
}

setup::Action newFaceLoad(core::FaceLoad::Kind kind)
{
    setup::FaceLoad load;
    load.kind = kind;
    return load;
}

setup::SolidAssignmentItem newSolidAssignment(const setup::Document& document)
{
    setup::SolidAssignmentItem item{.id = {}, .targets = {}, .data = {}};
    for (const setup::Item& i : document.items()) {
        if (const auto* m = std::get_if<setup::MaterialItem>(&i)) {
            item.data.material = m->data.name;
            break;
        }
    }
    return item;
}

setup::ShellAssignmentItem newShellAssignment(const setup::Document& document)
{
    constexpr double kThickness = 0.1; // m
    setup::ShellAssignmentItem item{.id = {}, .targets = {}, .data = {}};
    item.data.thickness = kThickness * setup::conversionFactor(setup::UnitSystem::NewtonMetre,
                                                               document.units(), q::kLength);
    for (const setup::Item& i : document.items()) {
        if (const auto* m = std::get_if<setup::MaterialItem>(&i)) {
            item.data.material = m->data.name;
            break;
        }
    }
    return item;
}

bool springOnFaces(const setup::SpringItem& spring)
{
    const setup::Targets& t = spring.targets;
    if (setup::onFaces(spring)) {
        return true;
    }
    return !t.groups.empty() && t.entities.empty() && t.elements.empty() && t.nodes.empty() &&
           t.regionEdges.empty() && std::ranges::all_of(t.groups, [](const setup::GroupTarget& g) {
               return g.dimension == 2;
           });
}

bool springOnShellEdges(const setup::SpringItem& spring, const setup::Document& document)
{
    const setup::Targets& t = spring.targets;
    return !t.surfaceEdges.empty() ||
           std::ranges::any_of(document.items(), [&](const setup::Item& item) {
               const auto* shell = std::get_if<setup::ShellAssignmentItem>(&item);
               return shell != nullptr &&
                      std::ranges::any_of(t.regionEdges, [&](const setup::RegionEdgeTarget& e) {
                          return std::ranges::find(shell->targets.entities, e.region) !=
                                 shell->targets.entities.end();
                      });
           });
}

std::optional<std::vector<std::pair<setup::ItemId, double>>>
termsOf(std::span<const std::pair<setup::ItemId, QString>> typed)
{
    std::vector<std::pair<setup::ItemId, double>> terms;
    for (const auto& [id, text] : typed) {
        const auto parsed = parseNumber(text);
        if (!parsed) {
            return std::nullopt;
        }
        const auto* factor = std::get_if<double>(&*parsed);
        if (factor != nullptr && *factor != 0.0) {
            terms.emplace_back(id, *factor);
        }
    }
    return terms;
}

namespace {

QStringList endChoices()
{
    return {FieldText::tr("Start"), FieldText::tr("End")};
}

int endIndex(core::BarEnd end)
{
    return end == core::BarEnd::End ? 1 : 0;
}

core::BarEnd endOf(int index)
{
    return index == 1 ? core::BarEnd::End : core::BarEnd::Start;
}

QStringList namesOf(const setup::Document& document, bool materials)
{
    QStringList names;
    for (const setup::Item& item : document.items()) {
        if (materials) {
            if (const auto* m = std::get_if<setup::MaterialItem>(&item)) {
                names.append(text(m->data.name));
            }
        } else if (const auto* s = std::get_if<setup::SectionItem>(&item)) {
            names.append(text(s->data.name));
        }
    }
    return names;
}

// A name chosen from `names`; a name not among them (an unknown material)
// is shown first, so that it can be seen and replaced.
template <typename T>
void nameChoice(Fields<T>& f, const QString& label, QStringList names,
                const std::function<std::string&(T&)>& at, const std::string& current)
{
    if (!names.contains(text(current))) {
        names.prepend(text(current));
    }
    f.choice(
        label, names,
        [names, at](const T& t) {
            return static_cast<int>(names.indexOf(text(at(const_cast<T&>(t))))); // NOLINT
        },
        [names, at](T& t, int index) { at(t) = names.at(index).toStdString(); });
}

void materialFields(std::vector<Field>& out, const setup::MaterialItem& item)
{
    Fields<setup::MaterialItem> f(out);
    f.name(FieldText::tr("Name"), [](auto& m) -> std::string& { return m.data.name; });
    f.info(FieldText::tr("Standard"), [](const auto& m) {
        return m.standard.empty() ? QString() : text(m.grade + " (" + m.standard + ")");
    });
    f.optional(FieldText::tr("E"), q::kStress, Range::Positive,
               [](auto& m) -> std::optional<double>& { return m.data.youngsModulus; });
    f.optional(FieldText::tr("ν"), q::kNone, Range::Poisson,
               [](auto& m) -> std::optional<double>& { return m.data.poissonsRatio; });
    f.optional(FieldText::tr("ρ"), q::kDensity, Range::NonNegative,
               [](auto& m) -> std::optional<double>& { return m.data.density; });
    f.optional(FieldText::tr("α"), q::kPerTemperature, Range::Any,
               [](auto& m) -> std::optional<double>& { return m.data.thermalExpansion; });
    f.optional(FieldText::tr("k"), q::kConductivity, Range::NonNegative,
               [](auto& m) -> std::optional<double>& { return m.data.conductivity; });
    f.optional(FieldText::tr("c"), q::kSpecificHeat, Range::NonNegative,
               [](auto& m) -> std::optional<double>& { return m.data.specificHeat; });
    // The extra properties, each with its own quantity (design §5.9).
    for (std::size_t k = 0; k < item.properties.size(); ++k) {
        f.number(text(item.properties[k].key), item.properties[k].quantity, Range::Any,
                 [k](auto& m) -> double& { return m.properties.at(k).value; });
    }
}

void sectionFields(std::vector<Field>& out, const setup::SectionItem& item)
{
    Fields<setup::SectionItem> f(out);
    f.name(FieldText::tr("Name"), [](auto& s) -> std::string& { return s.data.name; });
    if (!item.data.shape) {
        const auto generic = [&f](const QString& label, setup::Quantity quantity, Range range,
                                  std::optional<double> core::Section::* member) {
            f.optional(label, quantity, range,
                       [member](auto& s) -> std::optional<double>& { return s.data.*member; });
        };
        generic(FieldText::tr("A"), q::kArea, Range::Positive, &core::Section::area);
        generic(FieldText::tr("Iy"), q::kInertia, Range::Positive, &core::Section::inertiaY);
        generic(FieldText::tr("Iz"), q::kInertia, Range::Positive, &core::Section::inertiaZ);
        generic(FieldText::tr("Iyz"), q::kInertia, Range::Any, &core::Section::productOfInertia);
        generic(FieldText::tr("J"), q::kInertia, Range::NonNegative,
                &core::Section::torsionConstant);
        generic(FieldText::tr("Asy"), q::kArea, Range::Positive, &core::Section::shearAreaY);
        generic(FieldText::tr("Asz"), q::kArea, Range::Positive, &core::Section::shearAreaZ);
        generic(FieldText::tr("Iw"), q::kWarping, Range::NonNegative,
                &core::Section::warpingConstant);
        generic(FieldText::tr("βy"), q::kLength, Range::Any, &core::Section::monosymmetryY);
        generic(FieldText::tr("βz"), q::kLength, Range::Any, &core::Section::monosymmetryZ);
        return;
    }
    // The dimensions of a parametric shape, all positive lengths.
    const auto dimension = [&f](const QString& label, auto getter) {
        f.number(label, q::kLength, Range::Positive, getter);
    };
    std::visit(
        [&](const auto& shape) {
            using S = std::decay_t<decltype(shape)>;
            const auto of = [](auto& s) -> S& { return std::get<S>(*s.data.shape); };
            if constexpr (std::is_same_v<S, core::Rectangle>) {
                dimension(FieldText::tr("b"), [of](auto& s) -> double& { return of(s).b; });
                dimension(FieldText::tr("h"), [of](auto& s) -> double& { return of(s).h; });
            } else if constexpr (std::is_same_v<S, core::Circle>) {
                dimension(FieldText::tr("d"), [of](auto& s) -> double& { return of(s).d; });
            } else if constexpr (std::is_same_v<S, core::CircularTube>) {
                dimension(FieldText::tr("d"), [of](auto& s) -> double& { return of(s).d; });
                dimension(FieldText::tr("t"), [of](auto& s) -> double& { return of(s).t; });
            } else if constexpr (std::is_same_v<S, core::RectangularTube> ||
                                 std::is_same_v<S, core::Angle>) {
                dimension(FieldText::tr("b"), [of](auto& s) -> double& { return of(s).b; });
                dimension(FieldText::tr("h"), [of](auto& s) -> double& { return of(s).h; });
                dimension(FieldText::tr("t"), [of](auto& s) -> double& { return of(s).t; });
            } else if constexpr (std::is_same_v<S, core::ISection> ||
                                 std::is_same_v<S, core::Channel> || std::is_same_v<S, core::Tee>) {
                dimension(FieldText::tr("h"), [of](auto& s) -> double& { return of(s).h; });
                dimension(FieldText::tr("bf"), [of](auto& s) -> double& { return of(s).bf; });
                dimension(FieldText::tr("tf"), [of](auto& s) -> double& { return of(s).tf; });
                dimension(FieldText::tr("tw"), [of](auto& s) -> double& { return of(s).tw; });
            } else {
                // Thin-walled and solid polygons have their own editors.
                f.info(FieldText::tr("Shape"),
                       [](const auto&) { return FieldText::tr("Edited in its table"); });
            }
        },
        *item.data.shape);
}

void barFields(std::vector<Field>& out, const setup::BarAssignment& item,
               const setup::Document& document)
{
    Fields<setup::BarAssignment> f(out);
    f.choice(
        FieldText::tr("Kind"),
        {FieldText::tr("Truss 2D"), FieldText::tr("Truss 3D"), FieldText::tr("Beam 2D"),
         FieldText::tr("Beam 3D")},
        [](const auto& b) { return indexOf(b.data.kind); },
        [](auto& b, int i) { b.data.kind = fromIndex<core::ElementKind>(i); });
    nameChoice<setup::BarAssignment>(
        f, FieldText::tr("Material"), namesOf(document, true),
        [](auto& b) -> std::string& { return b.data.material; }, item.data.material);
    nameChoice<setup::BarAssignment>(
        f, FieldText::tr("Section"), namesOf(document, false),
        [](auto& b) -> std::string& { return b.data.section; }, item.data.section);
    f.choice(
        FieldText::tr("Theory"), {FieldText::tr("Euler-Bernoulli"), FieldText::tr("Timoshenko")},
        [](const auto& b) { return indexOf(b.data.theory); },
        [](auto& b, int i) { b.data.theory = fromIndex<core::BeamTheory>(i); });
    f.number(FieldText::tr("Roll angle (rad)"), q::kNone, Range::Any,
             [](auto& b) -> double& { return b.data.rollAngle; });
    f.flag(FieldText::tr("Warping"), [](auto& b) -> bool& { return b.data.warping; });
    f.choice(
        FieldText::tr("Curved beams"), {FieldText::tr("Arc"), FieldText::tr("Isoparametric")},
        [](const auto& b) { return indexOf(b.data.curved); },
        [](auto& b, int i) { b.data.curved = fromIndex<core::CurvedFormulation>(i); });
    // REQ-010-10: the limit of the truss element of the 008c.
    f.info(FieldText::tr("Warning"), [](const auto& b) {
        const bool truss =
            b.data.kind == core::ElementKind::Truss2D || b.data.kind == core::ElementKind::Truss3D;
        return truss ? FieldText::tr("A truss bar does not buckle between its nodes in the "
                                     "second order or the buckling analysis: model it as a "
                                     "beam for that.")
                     : QString();
    });
}

void detailFields(std::vector<Field>& out, const setup::Item& item)
{
    if (std::holds_alternative<setup::ConnectionItem>(item)) {
        Fields<setup::ConnectionItem> f(out);
        f.choice(
            FieldText::tr("End"), endChoices(), [](const auto& c) { return endIndex(c.data.end); },
            [](auto& c, int i) { c.data.end = endOf(i); });
        // Empty: rigid; 0: released; a positive value: a spring.
        static const std::array<const char*, 6> kForces{"N", "Vy", "Vz", "T", "My", "Mz"};
        for (std::size_t k = 0; k < kForces.size(); ++k) {
            f.optional(QString::fromLatin1(kForces.at(k)),
                       k < 3 ? q::kForcePerLength : q::kRotationalSpring, Range::NonNegative,
                       [k](auto& c) -> std::optional<double>& { return c.data.stiffness.at(k); });
        }
    } else if (std::holds_alternative<setup::OffsetItem>(item)) {
        Fields<setup::OffsetItem> f(out);
        f.vector(FieldText::tr("Start"), q::kLength,
                 [](auto& o) -> Eigen::Vector3d& { return o.data.start; });
        f.vector(FieldText::tr("End"), q::kLength,
                 [](auto& o) -> Eigen::Vector3d& { return o.data.end; });
        // REQ-036-07
        f.number(FieldText::tr("Along the shell normal"), q::kLength, Range::Any,
                 [](auto& o) -> double& { return o.data.alongNormal; });
    } else if (std::holds_alternative<setup::FoundationItem>(item)) {
        Fields<setup::FoundationItem> f(out);
        f.vector(FieldText::tr("kx, ky, kz"), q::kSpringPerLength,
                 [](auto& o) -> Eigen::Vector3d& { return o.data.translational; });
        f.number(FieldText::tr("Torsional"), q::kForce, Range::NonNegative,
                 [](auto& o) -> double& { return o.data.torsional; });
    } else if (std::holds_alternative<setup::WarpingEndItem>(item)) {
        Fields<setup::WarpingEndItem> f(out);
        f.choice(
            FieldText::tr("End"), endChoices(), [](const auto& w) { return endIndex(w.data.end); },
            [](auto& w, int i) { w.data.end = endOf(i); });
        f.choice(
            FieldText::tr("Condition"),
            {FieldText::tr("Free"), FieldText::tr("Restrained"), FieldText::tr("Spring"),
             FieldText::tr("Continuous")},
            [](const auto& w) { return indexOf(w.data.condition); },
            [](auto& w, int i) { w.data.condition = fromIndex<core::WarpingCondition>(i); });
        f.number(FieldText::tr("Spring"), kWarpingSpring, Range::NonNegative,
                 [](auto& w) -> double& { return w.data.stiffness; });
    }
}

void supportFields(std::vector<Field>& out)
{
    Fields<setup::SupportItem> f(out);
    static const std::array<std::pair<const char*, core::DofType>, 7> kDofs{
        {{"U", core::DofType::U},
         {"V", core::DofType::V},
         {"W", core::DofType::W},
         {"RX", core::DofType::RX},
         {"RY", core::DofType::RY},
         {"RZ", core::DofType::RZ},
         {"Warp", core::DofType::Warp}}};
    for (const auto& [name, dof] : kDofs) {
        const auto d = static_cast<std::size_t>(dof);
        f.flag(engineText(name), [d](auto& s) -> bool& { return s.held.at(d); });
    }
}

void loadCaseFields(std::vector<Field>& out, const setup::LoadCase& item)
{
    Fields<setup::LoadCase> f(out);
    f.name(FieldText::tr("Name"), [](auto& c) -> std::string& { return c.name; });
    // REQ-034-05: edited in a dialog of its own.
    f.info(FieldText::tr("Function of time"),
           [](const auto& c) { return timeFunctionText(c.time); });
    // REQ-010-26: the standard and the category of its action.
    QStringList standards{FieldText::tr("(none)")};
    for (const setup::ActionCategory& c : setup::actionCategories()) {
        if (!standards.contains(text(c.standard))) {
            standards.append(text(c.standard));
        }
    }
    f.choice(
        FieldText::tr("Standard"), standards,
        [standards](const auto& c) {
            return c.standard.empty() ? 0 : static_cast<int>(standards.indexOf(text(c.standard)));
        },
        [standards](auto& c, int i) {
            const std::string chosen = i == 0 ? std::string() : standards.at(i).toStdString();
            if (chosen != c.standard) {
                c.standard = chosen;
                c.category.clear();
            }
        });
    if (item.standard.empty()) {
        return;
    }
    QStringList codes{FieldText::tr("(none)")};
    QStringList labels{FieldText::tr("(none)")};
    for (const setup::ActionCategory& c : setup::actionCategories()) {
        if (c.standard == item.standard) {
            codes.append(text(c.code));
            labels.append(text(c.code) + QStringLiteral(" - ") + engineText(c.name));
        }
    }
    f.choice(
        FieldText::tr("Category"), labels,
        [codes](const auto& c) {
            const auto at = codes.indexOf(text(c.category));
            return at < 0 ? 0 : static_cast<int>(at);
        },
        [codes](auto& c, int i) {
            c.category = i == 0 ? std::string() : codes.at(i).toStdString();
        });
    f.info(FieldText::tr("ψ0, ψ1, ψ2"), [](const auto& c) {
        const setup::ActionCategory* category = setup::findCategory(c.standard, c.category);
        if (category == nullptr || !category->psi0) {
            return QString();
        }
        return QStringLiteral("%1, %2, %3")
            .arg(formatNumber(*category->psi0), formatNumber(category->psi1.value_or(0.0)),
                 formatNumber(category->psi2.value_or(0.0)));
    });
}

// REQ-024-11: the kind, the axes of a traction, uniform or linear, and the
// values (force per area) at the start and, linear, at the end.
void edgeLoadFields(Fields<setup::EdgeLoad>& f, const setup::EdgeLoad& load)
{
    f.choice(
        FieldText::tr("Kind"), edgeLoadKindNames(), [](const auto& a) { return indexOf(a.kind); },
        [](auto& a, int i) { a.kind = fromIndex<setup::EdgeLoad::Kind>(i); });
    const bool pressure = load.kind == setup::EdgeLoad::Kind::Pressure;
    if (!pressure) {
        f.choice(
            FieldText::tr("Axes"), edgeAxesNames(), [](const auto& a) { return indexOf(a.axes); },
            [](auto& a, int i) { a.axes = fromIndex<core::EdgeAxes>(i); });
    }
    f.flag(FieldText::tr("Linear"), [](auto& a) -> bool& { return a.linear; });
    const bool global = load.axes == core::EdgeAxes::Global;
    const QString first =
        pressure ? FieldText::tr("p") : (global ? FieldText::tr("tx") : FieldText::tr("tn"));
    const QString second = global ? FieldText::tr("ty") : FieldText::tr("tt");
    const auto label = [&load](const QString& name, bool end) {
        if (!load.linear) {
            return name;
        }
        return end ? FieldText::tr("%1 at end").arg(name) : FieldText::tr("%1 at start").arg(name);
    };
    f.number(label(first, false), q::kStress, Range::Any,
             [](auto& a) -> double& { return a.start.x(); });
    if (!pressure) {
        f.number(label(second, false), q::kStress, Range::Any,
                 [](auto& a) -> double& { return a.start.y(); });
    }
    if (load.linear) {
        f.number(label(first, true), q::kStress, Range::Any,
                 [](auto& a) -> double& { return a.end.x(); });
        if (!pressure) {
            f.number(label(second, true), q::kStress, Range::Any,
                     [](auto& a) -> double& { return a.end.y(); });
        }
    }
}

// REQ-025-11: the kind and the value, force per area: p (positive inward)
// or the traction in global axes.
void faceLoadFields(Fields<setup::FaceLoad>& f, const setup::FaceLoad& load)
{
    f.choice(
        FieldText::tr("Kind"), faceLoadKindNames(), [](const auto& a) { return indexOf(a.kind); },
        [](auto& a, int i) { a.kind = fromIndex<core::FaceLoad::Kind>(i); });
    if (load.kind == core::FaceLoad::Kind::Pressure) {
        f.number(FieldText::tr("p"), q::kStress, Range::Any,
                 [](auto& a) -> double& { return a.value.x(); });
        return;
    }
    f.vector(FieldText::tr("Traction"), q::kStress,
             [](auto& a) -> Eigen::Vector3d& { return a.value; });
}

void loadFields(std::vector<Field>& out, const setup::LoadItem& item)
{
    std::visit(
        [&](const auto& action) {
            using A = std::decay_t<decltype(action)>;
            Fields<A> f(out);
            if constexpr (std::is_same_v<A, core::NodalForce>) {
                f.vector(FieldText::tr("Force"), q::kForce,
                         [](auto& a) -> Eigen::Vector3d& { return a.force; });
                f.vector(FieldText::tr("Moment"), q::kMoment,
                         [](auto& a) -> Eigen::Vector3d& { return a.moment; });
                f.number(FieldText::tr("Bimoment"), q::kBimoment, Range::Any,
                         [](auto& a) -> double& { return a.bimoment; });
            } else if constexpr (std::is_same_v<A, core::DistributedLoad> ||
                                 std::is_same_v<A, core::ConcentratedLoad>) {
                f.choice(
                    FieldText::tr("Axes"), {FieldText::tr("Global"), FieldText::tr("Local")},
                    [](const auto& a) { return indexOf(a.axes); },
                    [](auto& a, int i) { a.axes = fromIndex<core::Axes>(i); });
                if constexpr (std::is_same_v<A, core::DistributedLoad>) {
                    f.vector(FieldText::tr("Start value"), q::kForcePerLength,
                             [](auto& a) -> Eigen::Vector3d& { return a.startValue; });
                    f.vector(FieldText::tr("End value"), q::kForcePerLength,
                             [](auto& a) -> Eigen::Vector3d& { return a.endValue; });
                    f.flag(FieldText::tr("From as a fraction"),
                           [](auto& a) -> bool& { return a.from.fraction; });
                    f.number(action.from.fraction ? FieldText::tr("From")
                                                  : FieldText::tr("From (length)"),
                             action.from.fraction ? q::kNone : q::kLength, Range::NonNegative,
                             [](auto& a) -> double& { return a.from.value; });
                    f.flag(FieldText::tr("To as a fraction"),
                           [](auto& a) -> bool& { return a.to.fraction; });
                    f.number(action.to.fraction ? FieldText::tr("To")
                                                : FieldText::tr("To (length)"),
                             action.to.fraction ? q::kNone : q::kLength, Range::NonNegative,
                             [](auto& a) -> double& { return a.to.value; });
                    f.number(FieldText::tr("Start torque"), q::kForce, Range::Any,
                             [](auto& a) -> double& { return a.startTorque; });
                    f.number(FieldText::tr("End torque"), q::kForce, Range::Any,
                             [](auto& a) -> double& { return a.endTorque; });
                } else {
                    f.vector(FieldText::tr("Force"), q::kForce,
                             [](auto& a) -> Eigen::Vector3d& { return a.force; });
                    f.vector(FieldText::tr("Moment"), q::kMoment,
                             [](auto& a) -> Eigen::Vector3d& { return a.moment; });
                    f.flag(FieldText::tr("At as a fraction"),
                           [](auto& a) -> bool& { return a.at.fraction; });
                    f.number(action.at.fraction ? FieldText::tr("At")
                                                : FieldText::tr("At (length)"),
                             action.at.fraction ? q::kNone : q::kLength, Range::NonNegative,
                             [](auto& a) -> double& { return a.at.value; });
                }
            } else if constexpr (std::is_same_v<A, setup::SelfWeight>) {
                f.vector(FieldText::tr("Acceleration"), q::kAcceleration,
                         [](auto& a) -> Eigen::Vector3d& { return a.acceleration; });
            } else if constexpr (std::is_same_v<A, core::TemperatureChange>) {
                f.number(FieldText::tr("ΔT"), q::kTemperature, Range::Any,
                         [](auto& a) -> double& { return a.deltaT; });
            } else if constexpr (std::is_same_v<A, core::TemperatureGradient>) {
                f.number(FieldText::tr("dT/dy"), q::kGradient, Range::Any,
                         [](auto& a) -> double& { return a.alongY; });
                f.number(FieldText::tr("dT/dz"), q::kGradient, Range::Any,
                         [](auto& a) -> double& { return a.alongZ; });
            } else if constexpr (std::is_same_v<A, core::InitialStrain>) {
                f.number(FieldText::tr("Strain"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain; });
            } else if constexpr (std::is_same_v<A, setup::Settlement>) {
                const QStringList kDofs{QStringLiteral("U"),  QStringLiteral("V"),
                                        QStringLiteral("W"),  QStringLiteral("RX"),
                                        QStringLiteral("RY"), QStringLiteral("RZ"),
                                        QStringLiteral("T"),  engineText("Warp")};
                f.choice(
                    FieldText::tr("Dof"), kDofs, [](const auto& a) { return indexOf(a.dof); },
                    [](auto& a, int i) { a.dof = fromIndex<core::DofType>(i); });
                setup::Quantity quantity = q::kNone;
                switch (action.dof) {
                case core::DofType::U:
                case core::DofType::V:
                case core::DofType::W:
                    quantity = q::kLength;
                    break;
                case core::DofType::T:
                    quantity = q::kTemperature;
                    break;
                case core::DofType::Warp:
                    quantity = kPerLength;
                    break;
                default:
                    break; // radians
                }
                f.number(FieldText::tr("Value"), quantity, Range::Any,
                         [](auto& a) -> double& { return a.value; });
            } else if constexpr (std::is_same_v<A, setup::EdgeLoad>) {
                edgeLoadFields(f, action);
            } else if constexpr (std::is_same_v<A, core::PlaneInitialStrain>) {
                // REQ-024-12: eps_x, eps_y, gamma_xy and eps_theta.
                f.number(FieldText::tr("εx"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.xx; });
                f.number(FieldText::tr("εy"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.yy; });
                f.number(FieldText::tr("γxy"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.xy; });
                f.number(FieldText::tr("εθ (axisymmetric)"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.zz; });
            } else if constexpr (std::is_same_v<A, setup::FaceLoad>) {
                faceLoadFields(f, action);
            } else if constexpr (std::is_same_v<A, core::SolidInitialStrain>) {
                // REQ-025-04: the six components, engineering shear.
                f.number(FieldText::tr("εx"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.xx; });
                f.number(FieldText::tr("εy"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.yy; });
                f.number(FieldText::tr("εz"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.zz; });
                f.number(FieldText::tr("γxy"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.xy; });
                f.number(FieldText::tr("γyz"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.yz; });
                f.number(FieldText::tr("γzx"), q::kNone, Range::Any,
                         [](auto& a) -> double& { return a.strain.zx; });
            } else if constexpr (std::is_same_v<A, setup::ShellEdgeLoad>) {
                // REQ-035-04: per length; the moment about the edge.
                f.choice(
                    FieldText::tr("Axes"), shellEdgeAxesNames(),
                    [](const auto& a) { return indexOf(a.axes); },
                    [](auto& a, int i) { a.axes = fromIndex<core::ShellEdgeAxes>(i); });
                f.vector(FieldText::tr("Force per length"), q::kForcePerLength,
                         [](auto& a) -> Eigen::Vector3d& { return a.force; });
                f.number(FieldText::tr("Moment per length, about the edge"), q::kForce, Range::Any,
                         [](auto& a) -> double& { return a.moment; });
            } else if constexpr (std::is_same_v<A, core::ShellGradient>) {
                // REQ-035-04: positive hotter on the side of the normal.
                f.number(FieldText::tr("Gradient along the normal"), q::kGradient, Range::Any,
                         [](auto& a) -> double& { return a.alongNormal; });
            }
        },
        item.action);
}

// REQ-028-10: the integration of a 2D or 3D assignment (Full or Reduced),
// and with Reduced the note of the types it applies to: the others take
// Full whatever the choice.
template <typename T>
void integrationFields(Fields<T>& f, core::Integration current, bool solids)
{
    f.choice(
        FieldText::tr("Integration"), integrationNames(),
        [](const auto& p) { return indexOf(p.data.integration); },
        [](auto& p, int i) { p.data.integration = fromIndex<core::Integration>(i); });
    if (current == core::Integration::Reduced) {
        f.info(FieldText::tr("Note"),
               [solids](const auto&) { return reducedIntegrationNote(solids); });
    }
}

// REQ-024-06, 07: material, state, thickness (plane stress only) and the
// formulation of the Quad4; REQ-028-10: the integration.
void planeFields(std::vector<Field>& out, const setup::PlaneAssignmentItem& item,
                 const setup::Document& document)
{
    Fields<setup::PlaneAssignmentItem> f(out);
    nameChoice<setup::PlaneAssignmentItem>(
        f, FieldText::tr("Material"), namesOf(document, true),
        [](auto& p) -> std::string& { return p.data.material; }, item.data.material);
    f.choice(
        FieldText::tr("State"), planeStateNames(),
        [](const auto& p) { return indexOf(p.data.state); },
        [](auto& p, int i) { p.data.state = fromIndex<core::PlaneState>(i); });
    if (item.data.state == core::PlaneState::PlaneStress) {
        f.number(FieldText::tr("Thickness"), q::kLength, Range::Positive,
                 [](auto& p) -> double& { return p.data.thickness; });
    }
    f.choice(
        FieldText::tr("Quad formulation"), quadFormulationNames(),
        [](const auto& p) { return indexOf(p.data.quad); },
        [](auto& p, int i) { p.data.quad = fromIndex<core::QuadFormulation>(i); });
    integrationFields(f, item.data.integration, false);
}

// REQ-025-06: the material and the formulation of the Hex8; REQ-028-10: the
// integration.
void solidFields(std::vector<Field>& out, const setup::SolidAssignmentItem& item,
                 const setup::Document& document)
{
    Fields<setup::SolidAssignmentItem> f(out);
    nameChoice<setup::SolidAssignmentItem>(
        f, FieldText::tr("Material"), namesOf(document, true),
        [](auto& p) -> std::string& { return p.data.material; }, item.data.material);
    f.choice(
        FieldText::tr("Hex8 formulation"), hexFormulationNames(),
        [](const auto& p) { return indexOf(p.data.hex); },
        [](auto& p, int i) { p.data.hex = fromIndex<core::HexFormulation>(i); });
    integrationFields(f, item.data.integration, true);
}

// REQ-035-03: material, thickness, the direction the local x axis comes from
// (automatic, or a vector projected on the surface) and the flip of the
// normal.
void shellFields(std::vector<Field>& out, const setup::ShellAssignmentItem& item,
                 const setup::Document& document)
{
    using Item = setup::ShellAssignmentItem;
    Fields<Item> f(out);
    nameChoice<Item>(
        f, FieldText::tr("Material"), namesOf(document, true),
        [](auto& p) -> std::string& { return p.data.material; }, item.data.material);
    f.number(FieldText::tr("Thickness"), q::kLength, Range::Positive,
             [](auto& p) -> double& { return p.data.thickness; });
    f.choice(
        FieldText::tr("Local x axis"),
        {FieldText::tr("Automatic (from the global X)"), FieldText::tr("From a direction")},
        [](const Item& p) { return p.data.reference ? 1 : 0; },
        [](Item& p, int i) {
            if (i == 0) {
                p.data.reference.reset();
            } else if (!p.data.reference) {
                p.data.reference = Eigen::Vector3d::UnitX();
            }
        });
    if (item.data.reference) {
        out.push_back({.label = FieldText::tr("Direction of x"),
                       .kind = FieldKind::Vector,
                       .quantity = q::kNone,
                       .optional = false,
                       .range = Range::Any,
                       .choices = {},
                       .get =
                           [](const setup::Item& i) {
                               return FieldValue{
                                   part<Item>(i).data.reference.value_or(Eigen::Vector3d::UnitX())};
                           },
                       .set =
                           [](setup::Item& i, const FieldValue& v) {
                               // A zero vector is no direction.
                               const auto* x = std::get_if<Eigen::Vector3d>(&v);
                               if (x == nullptr || !x->allFinite() || !(x->norm() > 0.0)) {
                                   return false;
                               }
                               part<Item>(i).data.reference = *x;
                               return true;
                           }});
    }
    f.flag(FieldText::tr("Flip the normal"), [](auto& p) -> bool& { return p.data.flip; });
}

// REQ-024-14: on region edges, a stiffness per length per length in the
// axes chosen; on nodes, kx, ky, kz and the rotational ones.
// REQ-025-13: on faces, a stiffness per area per length: kx, ky, kz in
// global axes, or kn and kt.
// REQ-035-05: on edges of shells, also kz and the rotational ones, moment per
// radian per length, in global axes only.
void springFields(std::vector<Field>& out, const setup::SpringItem& item,
                  const setup::Document& document, bool faceSpring)
{
    Fields<setup::SpringItem> f(out);
    if (faceSpring || springOnFaces(item)) {
        f.choice(
            FieldText::tr("Axes"), faceAxesNames(), [](const auto& s) { return indexOf(s.axes); },
            [](auto& s, int i) { s.axes = fromIndex<core::EdgeAxes>(i); });
        if (item.axes == core::EdgeAxes::Global) {
            f.number(FieldText::tr("kx"), kSpringPerArea, Range::NonNegative,
                     [](auto& s) -> double& { return s.translational.x(); });
            f.number(FieldText::tr("ky"), kSpringPerArea, Range::NonNegative,
                     [](auto& s) -> double& { return s.translational.y(); });
            f.number(FieldText::tr("kz"), kSpringPerArea, Range::NonNegative,
                     [](auto& s) -> double& { return s.translational.z(); });
        } else {
            f.number(FieldText::tr("kn"), kSpringPerArea, Range::NonNegative,
                     [](auto& s) -> double& { return s.translational.x(); });
            // The tangential stiffness is isotropic in the face: y and z.
            f.number(FieldText::tr("kt"), kSpringPerArea, Range::NonNegative,
                     [](auto& s) -> double& { return s.translational.y(); });
        }
        return;
    }
    if (setup::onEdges(item)) {
        const bool shells = springOnShellEdges(item, document);
        // Shown on shells only to put other axes right.
        if (!shells || item.axes != core::EdgeAxes::Global) {
            f.choice(
                FieldText::tr("Axes"), edgeAxesNames(),
                [](const auto& s) { return indexOf(s.axes); },
                [](auto& s, int i) { s.axes = fromIndex<core::EdgeAxes>(i); });
        }
        const bool global = item.axes == core::EdgeAxes::Global;
        f.number(global ? FieldText::tr("kx") : FieldText::tr("kn"), q::kSpringPerLength,
                 Range::NonNegative, [](auto& s) -> double& { return s.translational.x(); });
        f.number(global ? FieldText::tr("ky") : FieldText::tr("kt"), q::kSpringPerLength,
                 Range::NonNegative, [](auto& s) -> double& { return s.translational.y(); });
        if (shells) {
            f.number(FieldText::tr("kz"), q::kSpringPerLength, Range::NonNegative,
                     [](auto& s) -> double& { return s.translational.z(); });
            f.vector(FieldText::tr("Rotational, per length"), q::kForce,
                     [](auto& s) -> Eigen::Vector3d& { return s.rotational; });
        }
        return;
    }
    f.number(FieldText::tr("kx"), q::kForcePerLength, Range::NonNegative,
             [](auto& s) -> double& { return s.translational.x(); });
    f.number(FieldText::tr("ky"), q::kForcePerLength, Range::NonNegative,
             [](auto& s) -> double& { return s.translational.y(); });
    f.number(FieldText::tr("kz"), q::kForcePerLength, Range::NonNegative,
             [](auto& s) -> double& { return s.translational.z(); });
    f.vector(FieldText::tr("Rotational"), q::kRotationalSpring,
             [](auto& s) -> Eigen::Vector3d& { return s.rotational; });
}

// REQ-033-09: the mass and its moments of inertia about x, y and z.
void nodalMassFields(std::vector<Field>& out)
{
    Fields<setup::NodalMassItem> f(out);
    f.number(FieldText::tr("Mass"), q::kMass, Range::NonNegative,
             [](auto& m) -> double& { return m.data.mass; });
    f.number(FieldText::tr("Inertia about x"), q::kMassInertia, Range::NonNegative,
             [](auto& m) -> double& { return m.data.inertia.x(); });
    f.number(FieldText::tr("Inertia about y"), q::kMassInertia, Range::NonNegative,
             [](auto& m) -> double& { return m.data.inertia.y(); });
    f.number(FieldText::tr("Inertia about z"), q::kMassInertia, Range::NonNegative,
             [](auto& m) -> double& { return m.data.inertia.z(); });
}

// REQ-036-02 to 04: what the connection passes, and how far it reaches.
void solidConnectionFields(std::vector<Field>& out)
{
    Fields<setup::SolidConnectionItem> f(out);
    f.choice(
        FieldText::tr("Kind"), connectionKindNames(),
        [](const auto& c) { return static_cast<int>(c.data.kind); },
        [](auto& c, int i) { c.data.kind = static_cast<core::ConnectionKind>(i); });
    f.number(FieldText::tr("Reach (0: automatic)"), q::kLength, Range::NonNegative,
             [](auto& c) -> double& { return c.data.reach; });
}

} // namespace

std::vector<Field> fieldsOf(const setup::Item& item, const setup::Document& document,
                            bool faceSpring)
{
    std::vector<Field> out;
    std::visit(
        [&](const auto& i) {
            using T = std::decay_t<decltype(i)>;
            if constexpr (std::is_same_v<T, setup::MaterialItem>) {
                materialFields(out, i);
            } else if constexpr (std::is_same_v<T, setup::SectionItem>) {
                sectionFields(out, i);
            } else if constexpr (std::is_same_v<T, setup::BarAssignment>) {
                barFields(out, i, document);
            } else if constexpr (std::is_same_v<T, setup::SupportItem>) {
                supportFields(out);
            } else if constexpr (std::is_same_v<T, setup::LoadCase>) {
                loadCaseFields(out, i);
            } else if constexpr (std::is_same_v<T, setup::LoadItem>) {
                loadFields(out, i);
            } else if constexpr (std::is_same_v<T, setup::PlaneAssignmentItem>) {
                planeFields(out, i, document);
            } else if constexpr (std::is_same_v<T, setup::SpringItem>) {
                springFields(out, i, document, faceSpring);
            } else if constexpr (std::is_same_v<T, setup::NodalMassItem>) {
                nodalMassFields(out);
            } else if constexpr (std::is_same_v<T, setup::SolidAssignmentItem>) {
                solidFields(out, i, document);
            } else if constexpr (std::is_same_v<T, setup::ShellAssignmentItem>) {
                shellFields(out, i, document);
            } else if constexpr (std::is_same_v<T, setup::SolidConnectionItem>) {
                solidConnectionFields(out);
            } else if constexpr (std::is_same_v<T, setup::Combination>) {
                Fields<setup::Combination> f(out);
                f.name(FieldText::tr("Name"), [](auto& c) -> std::string& { return c.name; });
            } else {
                detailFields(out, item);
            }
        },
        item);
    return out;
}

std::optional<FieldValue> parseNumber(const QString& input)
{
    const QString trimmed = input.trimmed();
    if (trimmed.isEmpty()) {
        return FieldValue{};
    }
    bool ok = false;
    const double value = QLocale::c().toDouble(trimmed, &ok);
    if (!ok || !std::isfinite(value)) {
        return std::nullopt;
    }
    return FieldValue{value};
}

QString formatNumber(double value)
{
    return QLocale::c().toString(value, 'g', 12);
}

namespace {

// One shown value of an entity.
struct EntityDatum
{
    QString label;
    QString text;
    setup::Quantity quantity;
};

QString pointText(const geom::Vec3& p)
{
    return QStringLiteral("(%1, %2, %3)")
        .arg(formatNumber(p.x()), formatNumber(p.y()), formatNumber(p.z()));
}

QString degreesText(double radians)
{
    return formatNumber(radians * 180.0 / std::numbers::pi) + QStringLiteral("°");
}

// REQ-021-21: how the corners of a region are found and how many.
QString regionCornersText(const geom::RegionEntity& region, double tolerance)
{
    const geom::RegionCorners found = geom::regionCorners(region, tolerance);
    switch (found.problem) {
    case geom::RegionCorners::Problem::Holes:
        return FieldText::tr("None (holes)");
    case geom::RegionCorners::Problem::TooFew:
    case geom::RegionCorners::Problem::TooMany:
        return FieldText::tr("None (%1 found)").arg(found.automaticCount);
    case geom::RegionCorners::Problem::None:
        break;
    }
    const auto count = static_cast<int>(found.corners.size());
    return found.source == geom::RegionCorners::Source::Picked
               ? FieldText::tr("Picked (%1)").arg(count)
               : FieldText::tr("Auto (%1)").arg(count);
}

QString yesNo(bool on)
{
    return on ? FieldText::tr("Yes") : FieldText::tr("No");
}

QString typeText(const geom::EntityShape& shape)
{
    return std::visit(
        [](const auto& s) -> QString {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, geom::PointEntity>) {
                return FieldText::tr("Point");
            } else if constexpr (std::is_same_v<S, geom::LineEntity>) {
                return FieldText::tr("Line");
            } else if constexpr (std::is_same_v<S, geom::PolylineEntity>) {
                return FieldText::tr("Polyline");
            } else if constexpr (std::is_same_v<S, geom::CircleEntity>) {
                return FieldText::tr("Circle");
            } else if constexpr (std::is_same_v<S, geom::ArcEntity>) {
                return FieldText::tr("Arc");
            } else if constexpr (std::is_same_v<S, geom::EllipseEntity>) {
                return FieldText::tr("Ellipse");
            } else if constexpr (std::is_same_v<S, geom::DimensionEntity>) {
                return FieldText::tr("Dimension");
            } else if constexpr (std::is_same_v<S, geom::RegionEntity>) {
                return FieldText::tr("Region");
            } else if constexpr (std::is_same_v<S, geom::SolidEntity>) {
                return FieldText::tr("Solid");
            } else if constexpr (std::is_same_v<S, geom::SurfaceEntity>) {
                return FieldText::tr("Surface");
            } else {
                return FieldText::tr("Spline");
            }
        },
        shape);
}

EntityDatum lengthOf(const geom::Entity& entity)
{
    const std::unique_ptr<geom::Curve> curve = geom::curveOf(entity);
    return {.label = FieldText::tr("Length"),
            .text = curve ? formatNumber(geom::length(*curve)) : QString(),
            .quantity = q::kLength};
}

QString kindText(geom::DimensionKind kind)
{
    switch (kind) {
    case geom::DimensionKind::Linear:
        return FieldText::tr("Linear");
    case geom::DimensionKind::Aligned:
        return FieldText::tr("Aligned");
    case geom::DimensionKind::Angular:
        return FieldText::tr("Angular");
    case geom::DimensionKind::Radius:
        return FieldText::tr("Radius");
    case geom::DimensionKind::Diameter:
        return FieldText::tr("Diameter");
    }
    return {};
}

// The data of one entity, in the order shown; the length last (none for a
// point nor a dimension).
std::vector<EntityDatum> dataOf(const geom::Drawing& drawing, const geom::Entity& entity)
{
    std::vector<EntityDatum> data;
    const auto add = [&](const QString& label, const QString& text, setup::Quantity quantity = {}) {
        data.push_back({.label = label, .text = text, .quantity = quantity});
    };
    std::visit(
        [&](const auto& s) {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, geom::PointEntity>) {
                add(FieldText::tr("Position"), pointText(s.position), q::kLength);
            } else if constexpr (std::is_same_v<S, geom::LineEntity>) {
                add(FieldText::tr("Start"), pointText(s.start), q::kLength);
                add(FieldText::tr("End"), pointText(s.end), q::kLength);
            } else if constexpr (std::is_same_v<S, geom::PolylineEntity>) {
                add(FieldText::tr("Vertices"), QString::number(s.vertices.size()));
                add(FieldText::tr("Closed"), yesNo(s.closed));
            } else if constexpr (std::is_same_v<S, geom::CircleEntity>) {
                add(FieldText::tr("Center"), pointText(s.center), q::kLength);
                add(FieldText::tr("Radius"), formatNumber(s.radius), q::kLength);
            } else if constexpr (std::is_same_v<S, geom::ArcEntity>) {
                add(FieldText::tr("Center"), pointText(s.center), q::kLength);
                add(FieldText::tr("Radius"), formatNumber(s.radius), q::kLength);
                add(FieldText::tr("Start angle"), degreesText(s.startAngle));
                add(FieldText::tr("End angle"), degreesText(s.endAngle));
            } else if constexpr (std::is_same_v<S, geom::EllipseEntity>) {
                add(FieldText::tr("Center"), pointText(s.center), q::kLength);
                add(FieldText::tr("Major axis"), pointText(s.majorAxis), q::kLength);
                add(FieldText::tr("Ratio"), formatNumber(s.ratio));
            } else if constexpr (std::is_same_v<S, geom::DimensionEntity>) {
                // REQ-018-17: the kind, the measure (with the scale of its
                // style), and whether each origin is associated.
                const geom::DimStyle& style = geom::styleOf(drawing, s);
                add(FieldText::tr("Kind"), kindText(s.kind));
                const double measure = geom::measureOf(s, style);
                if (s.kind == geom::DimensionKind::Angular) {
                    add(FieldText::tr("Measure"), degreesText(measure));
                } else {
                    add(FieldText::tr("Measure"), formatNumber(measure), q::kLength);
                }
                for (std::size_t k = 0; k < s.anchors.size(); ++k) {
                    add(FieldText::tr("Origin %1 associated").arg(k + 1),
                        yesNo(s.anchors[k].has_value()));
                }
            } else if constexpr (std::is_same_v<S, geom::RegionEntity>) {
                // REQ-019-27: the area, the perimeter, the holes and the
                // centroid in the current UCS.
                const auto measured = geom::areaOf(entity);
                add(FieldText::tr("Area"), measured ? formatNumber(measured->area) : QString(),
                    q::kArea);
                add(FieldText::tr("Perimeter"),
                    measured ? formatNumber(measured->perimeter) : QString(), q::kLength);
                add(FieldText::tr("Holes"),
                    QString::number(s.loops.empty() ? 0 : s.loops.size() - 1));
                add(FieldText::tr("Centroid"),
                    pointText(drawing.currentUcs().toLocal(geom::regionCentroid(s))), q::kLength);
            } else if constexpr (std::is_same_v<S, geom::SolidEntity>) {
                // REQ-019b-23: the volume, the surface area, the faces and
                // the centroid in the current UCS, read only.
                const geom::SolidSummary& summary = geom::solidSummary(s);
                add(FieldText::tr("Volume"), formatNumber(summary.volume),
                    setup::Quantity{.length = 3});
                add(FieldText::tr("Surface area"), formatNumber(summary.area), q::kArea);
                add(FieldText::tr("Faces"), QString::number(summary.faces));
                add(FieldText::tr("Centroid"),
                    pointText(drawing.currentUcs().toLocal(summary.centroid)), q::kLength);
            } else if constexpr (std::is_same_v<S, geom::SurfaceEntity>) {
                // REQ-027-11: the area, the faces and the centroid of the
                // area in the current UCS, read only.
                const geom::SurfaceSummary summary = geom::surfaceSummary(s);
                add(FieldText::tr("Area"), formatNumber(summary.area), q::kArea);
                add(FieldText::tr("Faces"), QString::number(summary.faces));
                add(FieldText::tr("Centroid"),
                    pointText(drawing.currentUcs().toLocal(summary.centroid)), q::kLength);
            } else {
                add(FieldText::tr("Degree"), QString::number(s.degree));
                add(FieldText::tr("Control points"), QString::number(s.controlPoints.size()));
                add(FieldText::tr("Fit points"), QString::number(s.fitPoints.size()));
                add(FieldText::tr("Closed"), yesNo(s.closed));
            }
        },
        entity.shape);
    if (!std::holds_alternative<geom::PointEntity>(entity.shape) &&
        !geom::isLeftOutByCuts(entity)) {
        data.push_back(lengthOf(entity));
    }
    return data;
}

// The common value of `values`, or none when they differ.
template <typename T>
std::optional<T> common(const std::vector<T>& values)
{
    if (values.empty() ||
        std::ranges::any_of(values, [&](const T& v) { return v != values.front(); })) {
        return std::nullopt;
    }
    return values.front();
}

struct NamedColor
{
    const char* name = nullptr;
    geom::Color color;
};

// The colors offered by name, as the first seven of the AutoCAD index.
constexpr std::array<NamedColor, 7> kNamedColors{{
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "Red"), .color = {.r = 255, .g = 0, .b = 0}},
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "Yellow"),
     .color = {.r = 255, .g = 255, .b = 0}},
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "Green"),
     .color = {.r = 0, .g = 255, .b = 0}},
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "Cyan"),
     .color = {.r = 0, .g = 255, .b = 255}},
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "Blue"), .color = {.r = 0, .g = 0, .b = 255}},
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "Magenta"),
     .color = {.r = 255, .g = 0, .b = 255}},
    {.name = QT_TRANSLATE_NOOP("fem::app::FieldText", "White"),
     .color = {.r = 255, .g = 255, .b = 255}},
}};

EntityField layerField(const geom::Drawing& drawing,
                       const std::vector<const geom::Entity*>& entities)
{
    EntityField field{.label = FieldText::tr("Layer"), .role = EntityFieldRole::Layer};
    std::vector<geom::LayerId> of;
    of.reserve(entities.size());
    for (const geom::Entity* entity : entities) {
        of.push_back(entity->layer);
    }
    const std::optional<geom::LayerId> shared = common(of);
    for (const geom::Layer& layer : drawing.layers()) {
        if (shared && layer.id == *shared) {
            field.current = static_cast<int>(field.choices.size());
        }
        field.choices.append(QString::fromStdString(layer.name));
        field.layers.push_back(layer.id);
    }
    return field;
}

EntityField colorField(const std::vector<const geom::Entity*>& entities)
{
    EntityField field{.label = FieldText::tr("Color"), .role = EntityFieldRole::Color};
    std::vector<std::optional<geom::Color>> of;
    of.reserve(entities.size());
    for (const geom::Entity* entity : entities) {
        of.push_back(entity->color);
    }
    const std::optional<std::optional<geom::Color>> shared = common(of);
    const auto offer = [&](const QString& name, std::optional<geom::Color> color) {
        if (shared && *shared == color) {
            field.current = static_cast<int>(field.choices.size());
        }
        field.choices.append(name);
        field.colors.push_back(color);
    };
    offer(FieldText::tr("ByLayer"), std::nullopt);
    for (const NamedColor& named : kNamedColors) {
        offer(FieldText::tr(named.name), named.color);
    }
    // A color of its own, not among those above.
    if (shared && field.current < 0) {
        const geom::Color c = shared->value_or(geom::Color{});
        offer(QStringLiteral("%1, %2, %3").arg(c.r).arg(c.g).arg(c.b), c);
    }
    field.otherIndex = static_cast<int>(field.choices.size());
    field.choices.append(FieldText::tr("Other..."));
    return field;
}

// "Auto", in English or in the language of the user.
bool isAuto(const QString& typed)
{
    return typed.compare(QStringLiteral("auto"), Qt::CaseInsensitive) == 0 ||
           typed.compare(FieldText::tr("Auto"), Qt::CaseInsensitive) == 0;
}

// Feature 026 (REQ-026-17, 18): the mesh options of solids and the sweep of
// regions, each field with its own edit.

// A finite number, with the decimal point.
std::optional<double> numberIn(const QString& typed)
{
    bool ok = false;
    const double value = QLocale::c().toDouble(typed.trimmed(), &ok);
    return ok && std::isfinite(value) ? std::optional(value) : std::nullopt;
}

// "x, y, z" or "x, y" (z = 0), with or without parentheses.
std::optional<geom::Vec3> vectorIn(const QString& typed)
{
    static const QRegularExpression kSeparator(QStringLiteral(R"(\s*[,;]\s*|\s+)"));
    QString inner = typed.trimmed();
    if (inner.startsWith(QLatin1Char('(')) && inner.endsWith(QLatin1Char(')'))) {
        inner = inner.mid(1, inner.size() - 2).trimmed();
    }
    const QStringList parts = inner.split(kSeparator);
    if (parts.size() != 2 && parts.size() != 3) {
        return std::nullopt;
    }
    geom::Vec3 v = geom::Vec3::Zero();
    for (int k = 0; k < parts.size(); ++k) {
        const auto value = numberIn(parts[k]);
        if (!value) {
            return std::nullopt;
        }
        v(k) = *value;
    }
    return v;
}

// A vector shown without the rounding of the turns of the UCS ("1e-17",
// "-0").
QString cleanVectorText(geom::Vec3 v)
{
    const double small = 1e-14 * v.cwiseAbs().maxCoeff();
    for (int k = 0; k < 3; ++k) {
        if (std::abs(v(k)) <= small) {
            v(k) = 0.0;
        }
    }
    return pointText(v);
}

// A vector of the WCS in the axes of `ucs`.
geom::Vec3 directionToLocal(const geom::Ucs& ucs, const geom::Vec3& v)
{
    return {v.dot(ucs.x), v.dot(ucs.y), v.dot(ucs.z())};
}

geom::DrawingEdit changeMesh(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                             const std::function<void(geom::SolidMeshOptions&)>& change)
{
    return geom::changeSolidMesh(drawing, ids, change);
}

geom::DrawingEdit changeMesh(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                             const std::function<void(geom::RegionMeshOptions&)>& change)
{
    return geom::changeRegionMesh(drawing, ids, change);
}

geom::DrawingEdit changeMesh(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                             const std::function<void(geom::SurfaceMeshOptions&)>& change)
{
    return geom::changeSurfaceMesh(drawing, ids, change);
}

// Whether what an edit leaves is valid.
using EditCheck = std::function<bool(const geom::Drawing&, const geom::DrawingEdit&)>;

// REQ-026-17: every solid has a sweep in its mode and direction.
bool solidsAllow(const geom::Drawing& /*drawing*/, const geom::DrawingEdit& edit)
{
    return std::ranges::all_of(edit.added, [](const geom::Entity& entity) {
        return geom::allowedSweeps(std::get<geom::SolidEntity>(entity.shape)).has_value();
    });
}

// REQ-026-05: every region with a sweep can be swept.
bool regionsAllow(const geom::Drawing& drawing, const geom::DrawingEdit& edit)
{
    return std::ranges::all_of(edit.added, [&](const geom::Entity& entity) {
        const auto& region = std::get<geom::RegionEntity>(entity.shape);
        return !region.mesh.sweep || geom::regionSweep(region, drawing.tolerance()).has_value();
    });
}

// The fields of the options O (SolidMeshOptions or RegionMeshOptions) of the
// entities selected: the common value, or empty when they differ.
template <typename O>
class MeshOptionFields
{
public:
    MeshOptionFields(std::vector<O> options, std::vector<EntityField>& out)
        : m_options(std::move(options))
        , m_out(out)
    {}

    [[nodiscard]] const std::vector<O>& options() const { return m_options; }

    EntityField& choice(const QString& label, const QStringList& choices,
                        const std::function<int(const O&)>& get,
                        const std::function<void(O&, int)>& set)
    {
        EntityField field{.label = label, .role = EntityFieldRole::MeshOption};
        field.choices = choices;
        field.current = common(shown<int>(get)).value_or(-1);
        const auto count = static_cast<int>(choices.size());
        field.choose = [set, count](const geom::Drawing& drawing,
                                    std::span<const geom::EntityId> ids,
                                    int index) -> std::optional<geom::DrawingEdit> {
            if (index < 0 || index >= count) {
                return std::nullopt;
            }
            return changeMesh(drawing, ids, [&](O& o) { set(o, index); });
        };
        m_out.push_back(std::move(field));
        return m_out.back();
    }

    // `set` returns false for a text it refuses.
    void text(const QString& label, const QString& hint, setup::Quantity quantity,
              const std::function<QString(const O&)>& get,
              const std::function<bool(O&, const QString&)>& set, const EditCheck& check = {})
    {
        EntityField field{
            .label = label, .role = EntityFieldRole::MeshOption, .quantity = quantity};
        field.text = common(shown<QString>(get)).value_or(QString());
        field.hint = hint;
        field.type = [set, check](const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                                  const QString& typed) -> std::optional<geom::DrawingEdit> {
            bool valid = true;
            geom::DrawingEdit edit =
                changeMesh(drawing, ids, [&](O& o) { valid = set(o, typed) && valid; });
            if (!valid || (check && !check(drawing, edit))) {
                return std::nullopt;
            }
            return edit;
        };
        m_out.push_back(std::move(field));
    }

private:
    template <typename T>
    std::vector<T> shown(const std::function<T(const O&)>& get) const
    {
        std::vector<T> values;
        values.reserve(m_options.size());
        for (const O& o : m_options) {
            values.push_back(get(o));
        }
        return values;
    }

    std::vector<O> m_options;
    std::vector<EntityField>& m_out;
};

QStringList volumeElementNames()
{
    return {FieldText::tr("Hexahedra"), FieldText::tr("Prisms")};
}

// REQ-026-08: the layers, their grading and, when some are graded, its
// ratio.
template <typename O>
void layerFields(MeshOptionFields<O>& f, const std::function<geom::LayerOptions&(O&)>& at)
{
    const auto of = [at](const O& o) {
        O copy = o;
        return at(copy);
    };
    f.text(
        FieldText::tr("Layers"), FieldText::tr("Auto or a whole number"), {},
        [of](const O& o) {
            const auto count = of(o).count;
            return count ? QString::number(*count) : FieldText::tr("Auto");
        },
        [at](O& o, const QString& typed) {
            if (isAuto(typed)) {
                at(o).count.reset();
                return true;
            }
            bool ok = false;
            const int count = typed.toInt(&ok);
            if (!ok || count < 1) {
                return false;
            }
            at(o).count = count;
            return true;
        });
    f.choice(
        FieldText::tr("Layer grading"),
        {FieldText::tr("None"), FieldText::tr("Start"), FieldText::tr("End"),
         FieldText::tr("Both")},
        [of](const O& o) { return static_cast<int>(of(o).grading); },
        [at](O& o, int index) { at(o).grading = static_cast<geom::LayerOptions::Grading>(index); });
    if (std::ranges::all_of(f.options(), [of](const O& o) {
            return of(o).grading == geom::LayerOptions::Grading::None;
        })) {
        return;
    }
    f.text(
        FieldText::tr("Layer ratio"), FieldText::tr("Largest over smallest, 1 or more"), {},
        [of](const O& o) { return formatNumber(of(o).ratio); },
        [at](O& o, const QString& typed) {
            const auto ratio = numberIn(typed);
            if (!ratio || *ratio < 1.0) {
                return false;
            }
            at(o).ratio = *ratio;
            return true;
        });
}

// REQ-026-17, REQ-027-12: the mesh size, Auto or a length.
template <typename O>
void meshSizeField(MeshOptionFields<O>& f)
{
    f.text(
        FieldText::tr("Mesh size"), FieldText::tr("Auto or a length"), q::kLength,
        [](const O& o) { return o.size ? formatNumber(*o.size) : FieldText::tr("Auto"); },
        [](O& o, const QString& typed) {
            if (isAuto(typed)) {
                o.size.reset();
                return true;
            }
            const auto size = numberIn(typed);
            if (!size || *size <= 0.0) {
                return false;
            }
            o.size = size;
            return true;
        });
}

// REQ-027-12, 13: the element (Quad4 or Tri3) and the method of a mesh of
// faces.
template <typename O>
void faceMeshFields(MeshOptionFields<O>& f)
{
    f.choice(
        FieldText::tr("Mesh element"), {FieldText::tr("Quad"), FieldText::tr("Tri")},
        [](const O& o) { return o.element == geom::RegionElement::Quad ? 0 : 1; },
        [](O& o, int index) {
            o.element = index == 0 ? geom::RegionElement::Quad : geom::RegionElement::Tri;
        });
    f.choice(
        FieldText::tr("Mesh method"), {FieldText::tr("Free"), FieldText::tr("Structured")},
        [](const O& o) { return o.method == geom::RegionMethod::Free ? 0 : 1; },
        [](O& o, int index) {
            o.method = index == 0 ? geom::RegionMethod::Free : geom::RegionMethod::Structured;
        });
}

// REQ-027-11, 12: the mesh options of surfaces.
void surfaceMeshFields(std::vector<EntityField>& out,
                       const std::vector<const geom::Entity*>& surfaces)
{
    using O = geom::SurfaceMeshOptions;
    std::vector<O> options;
    options.reserve(surfaces.size());
    for (const geom::Entity* entity : surfaces) {
        options.push_back(std::get<geom::SurfaceEntity>(entity->shape).mesh);
    }
    MeshOptionFields<O> f(std::move(options), out);
    meshSizeField<O>(f);
    faceMeshFields<O>(f);
}

// REQ-026-17: the mesh options of solids. The direction is shown and typed
// in the axes of `ucs`. REQ-027-13: first the mesh type; when all are of
// type Surface, only the size, the element and the method of the mesh of
// their faces (the sweep options do not apply). REQ-037-01: when all are of
// type Tetrahedra, only the size.
void solidMeshFields(std::vector<EntityField>& out, const std::vector<const geom::Entity*>& solids,
                     const geom::Ucs& ucs)
{
    using O = geom::SolidMeshOptions;
    std::vector<O> options;
    options.reserve(solids.size());
    for (const geom::Entity* entity : solids) {
        options.push_back(std::get<geom::SolidEntity>(entity->shape).mesh);
    }
    const bool allSurface = std::ranges::all_of(
        options, [](const O& o) { return o.kind == geom::SolidMeshKind::Surface; });
    const bool allTetrahedra = std::ranges::all_of(
        options, [](const O& o) { return o.kind == geom::SolidMeshKind::Tetrahedra; });
    MeshOptionFields<O> f(std::move(options), out);
    // In the order of SolidMeshKind.
    f.choice(
        FieldText::tr("Mesh type"),
        {FieldText::tr("Sweep"), FieldText::tr("Surface"), FieldText::tr("Tetrahedra")},
        [](const O& o) { return static_cast<int>(o.kind); },
        [](O& o, int index) { o.kind = static_cast<geom::SolidMeshKind>(index); });
    meshSizeField<O>(f);
    if (allTetrahedra) {
        return;
    }
    if (allSurface) {
        faceMeshFields<O>(f);
        return;
    }
    f.choice(
        FieldText::tr("Mesh element"), volumeElementNames(),
        [](const O& o) { return o.element == geom::RegionElement::Quad ? 0 : 1; },
        [](O& o, int index) {
            o.element = index == 0 ? geom::RegionElement::Quad : geom::RegionElement::Tri;
        });
    f.choice(
        FieldText::tr("Start face mesh"), {FieldText::tr("Free"), FieldText::tr("Structured")},
        [](const O& o) { return o.method == geom::RegionMethod::Free ? 0 : 1; },
        [](O& o, int index) {
            o.method = index == 0 ? geom::RegionMethod::Free : geom::RegionMethod::Structured;
        });
    layerFields<O>(f, [](O& o) -> geom::LayerOptions& { return o.layers; });

    // The modes: Auto, then those of SweepKind.
    EntityField& mode =
        f.choice(FieldText::tr("Sweep mode"),
                 {FieldText::tr("Auto"), FieldText::tr("Extrusion"), FieldText::tr("Revolution")},
                 [](const O& o) { return o.mode ? 1 + static_cast<int>(*o.mode) : 0; }, {});
    mode.choose = [](const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                     int index) -> std::optional<geom::DrawingEdit> {
        if (index < 0 || index > 2) {
            return std::nullopt;
        }
        if (index == 0) {
            return geom::changeSolidMesh(drawing, ids, [](O& o) { o.mode.reset(); });
        }
        // A direction of the other mode does not hold this one back: it
        // goes back to Auto.
        for (const bool keepDirection : {true, false}) {
            geom::DrawingEdit edit = geom::changeSolidMesh(drawing, ids, [&](O& o) {
                o.mode = static_cast<geom::SweepKind>(index - 1);
                if (!keepDirection) {
                    o.direction.reset();
                }
            });
            if (solidsAllow(drawing, edit)) {
                return edit;
            }
        }
        return std::nullopt;
    };
    f.text(
        FieldText::tr("Sweep direction"), FieldText::tr("Auto or x, y, z"), {},
        [ucs](const O& o) {
            return o.direction ? cleanVectorText(directionToLocal(ucs, *o.direction))
                               : FieldText::tr("Auto");
        },
        [ucs](O& o, const QString& typed) {
            if (isAuto(typed)) {
                o.direction.reset();
                return true;
            }
            const auto v = vectorIn(typed);
            if (!v || !(v->norm() > 0.0)) {
                return false;
            }
            o.direction = ucs.directionToWorld(*v).normalized();
            return true;
        },
        [](const geom::Drawing& drawing, const geom::DrawingEdit& edit) {
            // Auto is always allowed.
            const bool automatic = std::ranges::all_of(edit.added, [](const geom::Entity& entity) {
                return !std::get<geom::SolidEntity>(entity.shape).mesh.direction;
            });
            return automatic || solidsAllow(drawing, edit);
        });
}

// REQ-026-05, 18: the sweep a region gets when the user picks a kind: a
// tenth of the diagonal of its box (one digit) along its normal, or a full
// turn about the left edge of its box. The box is in the axes of the UCS
// when the region lies in its plane.
std::optional<geom::RegionSweep>
defaultSweep(const geom::Drawing& drawing, const geom::RegionEntity& region, geom::SweepKind kind)
{
    const double tol = drawing.tolerance();
    const geom::WorkPlane frame = geom::massPropFrame(region, drawing.currentUcs(), tol);
    const auto properties = geom::areaProperties(std::span(&region, 1), frame, tol);
    if (!properties) {
        return std::nullopt;
    }
    const geom::Box& box = properties->box;
    geom::RegionSweep sweep{.kind = kind};
    if (kind == geom::SweepKind::Extrusion) {
        const double tenth = (box.max - box.min).norm() / 10.0;
        sweep.vector = QString::number(tenth, 'g', 1).toDouble() * region.normal.normalized();
    } else {
        sweep.axisPoint = frame.origin + box.min.x() * frame.axes.x + box.min.y() * frame.axes.y;
        sweep.axisDirection = frame.axes.y;
        sweep.angle = 2.0 * std::numbers::pi;
    }
    return sweep;
}

// The mesh options of each region of `ids` through `change`, which also sees
// the region; the edit only when each can be swept as it is left.
std::optional<geom::DrawingEdit>
sweepEdit(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
          const std::function<void(const geom::RegionEntity&, geom::RegionMeshOptions&)>& change)
{
    geom::DrawingEdit edit;
    for (const geom::EntityId& id : ids) {
        const geom::Entity* entity = drawing.find(id);
        if (entity == nullptr || !geom::isRegion(*entity)) {
            continue;
        }
        const auto& region = std::get<geom::RegionEntity>(entity->shape);
        geom::DrawingEdit one = geom::changeRegionMesh(
            drawing, std::span(&id, 1), [&](geom::RegionMeshOptions& o) { change(region, o); });
        std::ranges::move(one.removed, std::back_inserter(edit.removed));
        std::ranges::move(one.added, std::back_inserter(edit.added));
    }
    if (!regionsAllow(drawing, edit)) {
        return std::nullopt;
    }
    return edit;
}

// The kind picked for the regions of `ids`: 0 for none, then as SweepKind.
std::optional<geom::DrawingEdit> sweepKindEdit(const geom::Drawing& drawing,
                                               std::span<const geom::EntityId> ids, int index)
{
    using O = geom::RegionMeshOptions;
    if (index < 0 || index > 2) {
        return std::nullopt;
    }
    if (index == 0) {
        return geom::changeRegionMesh(drawing, ids, [](O& o) { o.sweep.reset(); });
    }
    const auto kind = static_cast<geom::SweepKind>(index - 1);
    bool made = true;
    auto edit = sweepEdit(drawing, ids, [&](const geom::RegionEntity& region, O& o) {
        if (o.sweep && o.sweep->kind == kind) {
            return;
        }
        auto sweep = defaultSweep(drawing, region, kind);
        if (!sweep) {
            made = false;
            return;
        }
        if (o.sweep) {
            sweep->layers = o.sweep->layers;
        }
        o.sweep = sweep;
    });
    return made ? std::move(edit) : std::nullopt;
}

// REQ-026-05: the height of an extrusion along the normal, or its vector in
// the axes of `ucs` when it is oblique.
QString sweepVectorText(const geom::RegionEntity& region, const geom::Ucs& ucs)
{
    const geom::Vec3& v = region.mesh.sweep->vector; // NOLINT(bugprone-unchecked-optional-access)
    const geom::Vec3 normal = region.normal.normalized();
    const double height = v.dot(normal);
    return (v - height * normal).norm() <= 1e-12 * v.norm()
               ? formatNumber(height)
               : cleanVectorText(directionToLocal(ucs, v));
}

// REQ-026-05, 18: the sweep of regions; its data when all have the same
// kind, the layers when all have one.
void sweepFields(std::vector<EntityField>& out, const std::vector<const geom::Entity*>& regions,
                 const geom::Ucs& ucs)
{
    using O = geom::RegionMeshOptions;
    std::vector<O> options;
    std::vector<int> kinds;
    std::vector<QString> vectors;
    for (const geom::Entity* entity : regions) {
        const auto& region = std::get<geom::RegionEntity>(entity->shape);
        options.push_back(region.mesh);
        kinds.push_back(region.mesh.sweep ? 1 + static_cast<int>(region.mesh.sweep->kind) : 0);
        vectors.push_back(region.mesh.sweep ? sweepVectorText(region, ucs) : QString());
    }
    MeshOptionFields<O> f(std::move(options), out);
    const std::optional<int> kind = common(kinds);
    EntityField& sweep =
        f.choice(FieldText::tr("Sweep"),
                 {FieldText::tr("None"), FieldText::tr("Extrusion"), FieldText::tr("Revolution")},
                 [](const O& o) { return o.sweep ? 1 + static_cast<int>(o.sweep->kind) : 0; }, {});
    sweep.choose = sweepKindEdit;
    if (std::ranges::find(kinds, 0) != kinds.end()) {
        return;
    }
    if (kind == 1) {
        // The height needs the normal of each region.
        EntityField field{.label = FieldText::tr("Sweep height"),
                          .role = EntityFieldRole::MeshOption,
                          .quantity = q::kLength};
        field.text = common(vectors).value_or(QString());
        field.hint = FieldText::tr("A height or x, y, z");
        field.type = [ucs](const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                           const QString& typed) -> std::optional<geom::DrawingEdit> {
            const auto height = numberIn(typed);
            const auto vector = vectorIn(typed);
            if (!height && !vector) {
                return std::nullopt;
            }
            return sweepEdit(drawing, ids, [&](const geom::RegionEntity& region, O& o) {
                if (o.sweep) {
                    o.sweep->vector = height ? *height * region.normal.normalized()
                                             : ucs.directionToWorld(*vector);
                }
            });
        };
        out.push_back(std::move(field));
    }
    // NOLINTBEGIN(bugprone-unchecked-optional-access): all have a sweep here.
    if (kind == 2) {
        const QString coordinates = QStringLiteral("x, y, z");
        f.text(
            FieldText::tr("Axis point"), coordinates, q::kLength,
            [ucs](const O& o) { return cleanVectorText(ucs.toLocal(o.sweep->axisPoint)); },
            [ucs](O& o, const QString& typed) {
                const auto p = vectorIn(typed);
                if (!p || !o.sweep) {
                    return false;
                }
                o.sweep->axisPoint = ucs.toWorld(*p);
                return true;
            },
            regionsAllow);
        f.text(
            FieldText::tr("Axis direction"), coordinates, {},
            [ucs](const O& o) {
                return cleanVectorText(directionToLocal(ucs, o.sweep->axisDirection));
            },
            [ucs](O& o, const QString& typed) {
                const auto v = vectorIn(typed);
                if (!v || !(v->norm() > 0.0) || !o.sweep) {
                    return false;
                }
                o.sweep->axisDirection = ucs.directionToWorld(*v).normalized();
                return true;
            },
            regionsAllow);
        f.text(
            FieldText::tr("Sweep angle"), FieldText::tr("Degrees, up to 360"), {},
            [](const O& o) { return degreesText(o.sweep->angle); },
            [](O& o, const QString& typed) {
                QString digits = typed;
                digits.remove(QStringLiteral("°"));
                const auto degrees = numberIn(digits);
                if (!degrees || !(*degrees > 0.0) || *degrees > 360.0 || !o.sweep) {
                    return false;
                }
                o.sweep->angle = *degrees / 180.0 * std::numbers::pi;
                return true;
            },
            regionsAllow);
    }
    layerFields<O>(f, [](O& o) -> geom::LayerOptions& { return o.sweep->layers; });
    // NOLINTEND(bugprone-unchecked-optional-access)
}

} // namespace

std::vector<EntityField> entityFieldsOf(const geom::Drawing& drawing,
                                        std::span<const geom::EntityId> ids)
{
    std::vector<const geom::Entity*> entities;
    for (const geom::EntityId id : ids) {
        if (const geom::Entity* entity = drawing.find(id)) {
            entities.push_back(entity);
        }
    }
    if (entities.empty()) {
        return {};
    }
    std::vector<QString> types;
    std::vector<std::vector<EntityDatum>> data;
    for (const geom::Entity* entity : entities) {
        types.push_back(typeText(entity->shape));
        data.push_back(dataOf(drawing, *entity));
    }
    std::vector<EntityField> fields;
    fields.push_back({.label = FieldText::tr("Type"),
                      .role = EntityFieldRole::Type,
                      .text = common(types).value_or(QString())});
    fields.push_back(layerField(drawing, entities));
    fields.push_back(colorField(entities));

    const bool oneKind = common(types).has_value();
    // REQ-019-27: a region has no length; mixed with others, no data.
    const bool allCurves = std::ranges::none_of(entities, [](const geom::Entity* e) {
        return std::holds_alternative<geom::PointEntity>(e->shape) || geom::isLeftOutByCuts(*e);
    });
    // The data of the first entity, each kept only where all agree; of
    // several kinds only the length (the last datum of every curve).
    std::vector<EntityDatum> shown = data.front();
    if (!oneKind) {
        shown = allCurves ? std::vector<EntityDatum>{shown.back()} : std::vector<EntityDatum>{};
    }
    for (std::size_t k = 0; k < shown.size(); ++k) {
        for (const std::vector<EntityDatum>& other : data) {
            const EntityDatum& datum = oneKind ? other[k] : other.back();
            if (datum.text != shown[k].text) {
                shown[k].text.clear();
            }
        }
        fields.push_back({.label = shown[k].label,
                          .role = EntityFieldRole::Data,
                          .quantity = shown[k].quantity,
                          .text = shown[k].text});
    }
    // REQ-018-17, 28: the style and the text of dimensions, after the
    // measure.
    if (oneKind && geom::isDimension(*entities.front())) {
        std::vector<geom::DimStyleId> styles;
        std::vector<std::string> texts;
        for (const geom::Entity* entity : entities) {
            const auto& d = std::get<geom::DimensionEntity>(entity->shape);
            styles.push_back(d.style);
            texts.push_back(d.text);
        }
        const std::optional<geom::DimStyleId> shared = common(styles);
        EntityField style{.label = FieldText::tr("Style"), .role = EntityFieldRole::DimStyle};
        for (const geom::DimStyle& s : drawing.dimStyles()) {
            if (shared && s.id == *shared) {
                style.current = static_cast<int>(style.choices.size());
            }
            style.choices.append(QString::fromStdString(s.name));
            style.styles.push_back(s.id);
        }
        const auto after = fields.begin() + 5; // Type, Layer, Color, Kind, Measure
        const auto at = fields.insert(after, std::move(style));
        fields.insert(at + 1, {.label = FieldText::tr("Text"),
                               .role = EntityFieldRole::DimText,
                               .text = QString::fromStdString(common(texts).value_or(""))});
    }
    // REQ-021-21: the mesh options of regions, after their data.
    if (oneKind && geom::isRegion(*entities.front())) {
        std::vector<QString> corners;
        std::vector<QString> divisions;
        std::vector<geom::RegionElement> elements;
        std::vector<geom::RegionMethod> methods;
        std::vector<QString> sizes;
        for (const geom::Entity* entity : entities) {
            const auto& r = std::get<geom::RegionEntity>(entity->shape);
            methods.push_back(r.mesh.method);
            sizes.push_back(r.mesh.size ? formatNumber(*r.mesh.size) : FieldText::tr("Auto"));
            corners.push_back(regionCornersText(r, drawing.tolerance()));
            divisions.push_back(r.mesh.divisions ? QStringLiteral("%1 \u00D7 %2")
                                                       .arg((*r.mesh.divisions)[0])
                                                       .arg((*r.mesh.divisions)[1])
                                                 : FieldText::tr("Auto"));
            elements.push_back(r.mesh.element);
        }
        // REQ-022-16: the method and the size; the corners and the
        // divisions, of the structured mesh, only shown while a region is free.
        EntityField method{.label = FieldText::tr("Mesh method"),
                           .role = EntityFieldRole::MeshMethod};
        method.choices = {FieldText::tr("Free"), FieldText::tr("Structured")};
        const auto sharedMethod = common(methods);
        if (sharedMethod) {
            method.current = *sharedMethod == geom::RegionMethod::Free ? 0 : 1;
        }
        fields.push_back(std::move(method));
        fields.push_back({.label = FieldText::tr("Mesh size"),
                          .role = EntityFieldRole::MeshSize,
                          .quantity = q::kLength,
                          .text = common(sizes).value_or(QString())});
        const bool anyFree = std::ranges::find(methods, geom::RegionMethod::Free) != methods.end();
        fields.push_back({.label = FieldText::tr("Mesh corners"),
                          .role = EntityFieldRole::Data,
                          .text = common(corners).value_or(QString())});
        fields.push_back({.label = FieldText::tr("Mesh divisions"),
                          .role = anyFree ? EntityFieldRole::Data : EntityFieldRole::MeshDivisions,
                          .text = common(divisions).value_or(QString())});
        EntityField element{.label = FieldText::tr("Mesh element"),
                            .role = EntityFieldRole::MeshElement};
        // REQ-026-05: the elements of a swept region are 3D.
        const bool allSwept = std::ranges::all_of(entities, [](const geom::Entity* e) {
            return std::get<geom::RegionEntity>(e->shape).mesh.sweep.has_value();
        });
        element.choices = allSwept ? volumeElementNames()
                                   : QStringList{FieldText::tr("Quad"), FieldText::tr("Tri")};
        if (const auto shared = common(elements)) {
            element.current = *shared == geom::RegionElement::Quad ? 0 : 1;
        }
        fields.push_back(std::move(element));
        sweepFields(fields, entities, drawing.currentUcs()); // REQ-026-18
    }
    if (oneKind && geom::isSolid(*entities.front())) {
        solidMeshFields(fields, entities, drawing.currentUcs()); // REQ-026-17
    }
    if (oneKind && geom::isSurface(*entities.front())) {
        surfaceMeshFields(fields, entities); // REQ-027-11, 12
    }
    return fields;
}

namespace {

// REQ-021-21: an edit of the mesh options of the regions among `ids`.
template <typename Change>
geom::DrawingEdit changedRegions(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                                 Change change)
{
    geom::DrawingEdit edit;
    for (const geom::EntityId id : ids) {
        const geom::Entity* entity = drawing.find(id);
        if (entity == nullptr || !geom::isRegion(*entity) ||
            std::ranges::find(edit.removed, id, &geom::Entity::id) != edit.removed.end()) {
            continue;
        }
        geom::Entity after = *entity;
        auto& options = std::get<geom::RegionEntity>(after.shape).mesh;
        const geom::RegionMeshOptions before = options;
        change(options);
        if (options != before) {
            edit.removed.push_back(*entity);
            edit.added.push_back(std::move(after));
        }
    }
    return edit;
}

} // namespace

std::optional<geom::DrawingEdit> regionSizeEdit(const geom::Drawing& drawing,
                                                std::span<const geom::EntityId> ids,
                                                const QString& text)
{
    const QString typed = text.trimmed();
    if (typed.isEmpty()) {
        return geom::DrawingEdit{};
    }
    std::optional<double> size;
    if (!isAuto(typed)) {
        bool ok = false;
        const double value = QLocale::c().toDouble(typed, &ok);
        if (!ok || !std::isfinite(value) || value <= 0.0) {
            return std::nullopt;
        }
        size = value;
    }
    return changedRegions(drawing, ids,
                          [&](geom::RegionMeshOptions& options) { options.size = size; });
}

std::optional<geom::DrawingEdit> regionDivisionsEdit(const geom::Drawing& drawing,
                                                     std::span<const geom::EntityId> ids,
                                                     const QString& text)
{
    const QString typed = text.trimmed();
    if (typed.isEmpty()) {
        return geom::DrawingEdit{};
    }
    std::optional<std::array<int, 2>> divisions;
    if (!isAuto(typed)) {
        static const QRegularExpression kPair(
            QStringLiteral(R"(^\s*(\d+)\s*(?:[xX\x{00D7},;]|\s)\s*(\d+)\s*$)"));
        const QRegularExpressionMatch match = kPair.match(typed);
        if (!match.hasMatch()) {
            return std::nullopt;
        }
        bool ok1 = false;
        bool ok2 = false;
        const int n1 = match.captured(1).toInt(&ok1);
        const int n2 = match.captured(2).toInt(&ok2);
        if (!ok1 || !ok2 || n1 < 1 || n2 < 1) {
            return std::nullopt;
        }
        divisions = std::array<int, 2>{n1, n2};
    }
    return changedRegions(drawing, ids,
                          [&](geom::RegionMeshOptions& options) { options.divisions = divisions; });
}

std::optional<geom::DrawingEdit> meshOptionTextEdit(const geom::Drawing& drawing,
                                                    std::span<const geom::EntityId> ids,
                                                    const EntityField& field, const QString& text)
{
    if (!field.type) {
        return std::nullopt;
    }
    const QString typed = text.trimmed();
    if (typed == field.text) {
        return geom::DrawingEdit{};
    }
    return field.type(drawing, ids, typed.isEmpty() ? FieldText::tr("Auto") : typed);
}

geom::DrawingEdit dimTextEdit(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                              const QString& text)
{
    return geom::assignDimText(drawing, ids, text.toStdString());
}

std::optional<geom::DrawingEdit> entityChoiceEdit(const geom::Drawing& drawing,
                                                  std::span<const geom::EntityId> ids,
                                                  const EntityField& field, int index)
{
    if (index < 0) {
        return std::nullopt;
    }
    if (field.choose) {
        return field.choose(drawing, ids, index); // REQ-026-18
    }
    const auto at = static_cast<std::size_t>(index);
    if (field.role == EntityFieldRole::Layer && at < field.layers.size()) {
        return geom::assignLayer(drawing, ids, field.layers[at]);
    }
    if (field.role == EntityFieldRole::Color && index != field.otherIndex &&
        at < field.colors.size()) {
        return geom::assignColor(drawing, ids, field.colors[at]);
    }
    if (field.role == EntityFieldRole::DimStyle && at < field.styles.size()) {
        return geom::assignDimStyle(drawing, ids, field.styles[at]);
    }
    // REQ-021-21: Quad (0) or Tri (1).
    // REQ-022-16: Free (0) or Structured (1).
    if (field.role == EntityFieldRole::MeshMethod && at < 2) {
        const geom::RegionMethod method =
            at == 0 ? geom::RegionMethod::Free : geom::RegionMethod::Structured;
        return changedRegions(
            drawing, ids, [method](geom::RegionMeshOptions& options) { options.method = method; });
    }
    if (field.role == EntityFieldRole::MeshElement && at < 2) {
        const geom::RegionElement element =
            at == 0 ? geom::RegionElement::Quad : geom::RegionElement::Tri;
        return changedRegions(drawing, ids, [element](geom::RegionMeshOptions& options) {
            options.element = element;
        });
    }
    return std::nullopt;
}

} // namespace fem::app
