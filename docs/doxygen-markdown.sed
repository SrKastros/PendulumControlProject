# Turns GitHub markdown into Doxygen markdown, so the guides read well in both.
/^```math$/,/^```$/{
  s/^```math$/\\f[/
  s/^```$/\\f]/
}
s/\$`([^`]+)`\$/\\f$\1\\f$/g
# Doxygen does not know the light and dark pictures of GitHub, so keep the light one.
/^ *<\/?picture>$/d
/^ *<source /d
s/src="docs\/media\//src="/
# The hardware folder is not part of the reference documentation.
s/\((\.\.\/)*hardware\/([^)]*)\)/(https:\/\/github.com\/SrKastros\/PendulumControlProject\/blob\/main\/hardware\/\2)/g
# Neither is the course.
s/\((\.\.\/)*curso\/([^)]*)\)/(https:\/\/github.com\/SrKastros\/PendulumControlProject\/blob\/main\/curso\/\2)/g
