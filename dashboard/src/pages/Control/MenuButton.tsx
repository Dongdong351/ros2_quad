import {
  Button,
  ButtonProps,
  Stack,
  Typography,
  useTheme,
} from "@mui/material";

interface MenuButtonProps extends ButtonProps {
  icon: React.ReactNode;
  label: string;
}

const MenuButton = (props: MenuButtonProps) => {
  const { icon, label, sx, ...others } = props;

  const theme = useTheme();

  return (
    <Button
      {...others}
      sx={{
        borderRadius: "50px",
        ...sx,
      }}
    >
      <Stack
        sx={{
          height: "100%",
          color: "white",
          justifyContent: "space-between",
          alignItems: "center",
          px: 1,
          "& .MuiSvgIcon-root": {
            fontSize: {
              xs: theme.typography.h4.fontSize,
              md: theme.typography.h3.fontSize,
            },
          },
        }}
      >
        {icon}
        <Typography
          variant="subtitle2"
          noWrap
          sx={{
            fontWeight: "bold",
          }}
        >
          {label}
        </Typography>
      </Stack>
    </Button>
  );
};

export default MenuButton;
