import { Button, ClickAwayListener, Collapse, Stack } from "@mui/material";
import { useCallback, useState } from "react";
import type { ReactNode } from "react";

import { WidgetsRounded as WidgetsRoundedIcon } from "@mui/icons-material";

interface MenuButtonGroupProps {
  children: ReactNode;
}

const MenuButtonGroup = ({ children }: MenuButtonGroupProps) => {
  const [isExpanded, setIsExpanded] = useState(false);

  const handleToggleExpand = useCallback(() => {
    setIsExpanded((prev) => !prev);
  }, []);

  return (
    <ClickAwayListener
      onClickAway={() => {
        setIsExpanded(false);
      }}
    >
      <Stack
        direction="row"
        sx={{
          p: 0.5,
          alignItems: "center",
          borderRadius: "50px",
          bgcolor: "rgba(0, 0, 0, 0.4)",
        }}
      >
        {/* 아이콘 버튼 */}
        <Button
          variant="contained"
          sx={{
            p: {
              xs: 1,
              sm: 1.5,
              md: 2,
            },
            minWidth: 0,
            minHeight: 0,
            borderRadius: "50%",
            aspectRatio: "1 / 1",
          }}
          onClick={handleToggleExpand}
        >
          <WidgetsRoundedIcon
            sx={{
              fontSize: {
                xs: "1.5rem",
                sm: "2rem",
                md: "2.5rem",
              },
            }}
          />
        </Button>

        {/* 확장형 버튼 그룹 */}
        <Collapse
          in={isExpanded}
          orientation="horizontal"
          sx={{
            height: "stretch",
          }}
        >
          <Stack
            direction="row"
            sx={{
              height: "stretch",
            }}
          >
            {children}
          </Stack>
        </Collapse>
      </Stack>
    </ClickAwayListener>
  );
};

export default MenuButtonGroup;
