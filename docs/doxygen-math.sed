# Turns GitHub math into Doxygen math, so docs/model.md reads well in both.
/^```math$/,/^```$/{
  s/^```math$/\\f[/
  s/^```$/\\f]/
}
s/\$`([^`]+)`\$/\\f$\1\\f$/g
